//! `SketchCurve::trim` (§7.2): remove the segment of a curve, bounded by its intersections
//! with the other curves of the sketch, that lies nearest a picked point.
//!
//! Every curve kind with a parametric form takes part, as target and as cutter: lines,
//! arcs, circles, ellipses, elliptical arcs, conics, control-point splines and fixed
//! splines. Line, arc and circle pairs intersect in closed form; every other pair is
//! sampled and the crossings are refined with Newton steps on both curves. A fitted spline
//! has no parametric form in the crate (`UNCERTAIN.md` item 70), so a trim that would need
//! one — as the target or as a possible cutter — fails with code 3 before anything changes.
//!
//! The cases:
//! - (a) trimming the start or end portion of a line, arc or elliptical arc modifies the
//!   original and returns it;
//! - (b) trimming the middle of such a curve deletes the original and returns two new
//!   curves;
//! - (c) trimming any portion of a closed curve (circle, ellipse, closed spline) deletes it
//!   and returns one new curve (an arc, an elliptical arc or a spline);
//! - (d) any spline or conic trim deletes the original and returns new curve(s) of its kind;
//! - (e) a curve with no intersections is deleted and an empty collection is returned.
//!
//! All replacement geometry is built before the sketch changes. With `createConstraints`
//! an end cut adds a Coincident constraint between the kept curve and the cutter at the cut
//! (the crate makes no point entity at the cut), a middle cut ties two line pieces with
//! Collinear and two arc pieces with Concentric (other pieces get one Coincident with their
//! cutter each), and a closed-curve trim adds one Coincident per end of the kept piece.
//! The kept curve keeps the sketch points that still sit on its defining points (ends,
//! centre). The returned order is U-32.

use std::f64::consts::TAU;

use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D, NurbsCurve3};
use cw_math::{Point3, Tolerance, Vector3};

use crate::constraints::GeometricConstraint;
use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{
    Sketch, all_finite, circle_circle_intersections, conic_nurbs, dedupe_boundaries,
    line_circle_params, line_line_param,
};
use crate::solve::features;

/// Segments per curve in the sampled intersection search.
const SAMPLES: usize = 256;

/// Newton iterations allowed to refine one sampled crossing.
const NEWTON_STEPS: usize = 60;

fn unsupported() -> SketchError {
    SketchError::InvalidGeometry("trim_unsupported_curve")
}

fn failed() -> SketchError {
    SketchError::InvalidGeometry("trim_failed")
}

/// A sketch curve in parametric form.
#[derive(Clone, Debug)]
enum Shape {
    /// `start + t·(end − start)`, `t` in `[0, 1]`.
    Line(SketchLine),
    /// The angle past the start angle, in `[0, sweep]`.
    Arc(Arc3D),
    /// The angle, in `[0, 2π)`.
    Circle(Circle3D),
    /// The eccentric angle, in `[0, 2π)`.
    Ellipse(Ellipse3D),
    /// The eccentric angle past the start angle, in `[0, sweep]`.
    EllipticalArc(EllipticalArc3D),
    /// The curve's own parameter.
    Nurbs(NurbsCurve3),
}

/// The point at angle `angle` of the ellipse with centre `c`, unit axes `u` and `v` and
/// radii `a` and `b`, and its derivative.
fn on_ellipse(c: Point3, u: Vector3, v: Vector3, a: f64, b: f64, angle: f64) -> (Point3, Vector3) {
    let (s, k) = angle.sin_cos();
    (c + u * (a * k) + v * (b * s), u * (-a * s) + v * (b * k))
}

/// The eccentric angle of `p` on the ellipse with centre `c`, unit axes `u`, `v` and radii
/// `a`, `b`, in `(−π, π]`.
fn angle_on(c: Point3, u: Vector3, v: Vector3, a: f64, b: f64, p: Point3) -> f64 {
    let d = p - c;
    (d.dot(v) / b).atan2(d.dot(u) / a)
}

/// The offset of `angle` past `start` for an arc of `sweep`: inside `[0, sweep]` for a
/// point on the arc, and for a point beyond either end the signed offset from the nearer
/// end (negative before the start).
fn arc_offset(angle: f64, start: f64, sweep: f64) -> f64 {
    let off = (angle - start).rem_euclid(TAU);
    if off > sweep && off - sweep > TAU - off {
        off - TAU
    } else {
        off
    }
}

impl Shape {
    /// The parametric form of `g`; `None` for a fitted spline (no form in the crate) or
    /// a spline whose definition the kernel refuses.
    fn of(g: &CurveGeometry) -> Option<Self> {
        Some(match g {
            CurveGeometry::Line(l) => Self::Line(*l),
            CurveGeometry::Arc(a) => Self::Arc(*a),
            CurveGeometry::Circle(c) => Self::Circle(*c),
            CurveGeometry::Ellipse(e) => Self::Ellipse(*e),
            CurveGeometry::EllipticalArc(e) => Self::EllipticalArc(*e),
            CurveGeometry::Conic { nurbs, .. } => Self::Nurbs(nurbs.clone()),
            CurveGeometry::ControlPointSpline {
                degree,
                control_points,
                knots,
            } => Self::Nurbs(
                NurbsCurve3::create_non_rational(control_points, *degree as usize, knots, false)
                    .ok()?,
            ),
            CurveGeometry::FixedSpline {
                degree,
                control_points,
                knots,
                weights,
                ..
            } => Self::Nurbs(
                match weights {
                    Some(w) => NurbsCurve3::create_rational(
                        control_points,
                        *degree as usize,
                        knots,
                        w,
                        false,
                    ),
                    None => NurbsCurve3::create_non_rational(
                        control_points,
                        *degree as usize,
                        knots,
                        false,
                    ),
                }
                .ok()?,
            ),
            CurveGeometry::FittedSpline { .. } => return None,
        })
    }

    /// The parameter interval.
    fn domain(&self) -> (f64, f64) {
        match self {
            Self::Line(_) => (0.0, 1.0),
            Self::Arc(a) => (0.0, a.sweep()),
            Self::EllipticalArc(e) => (0.0, e.sweep()),
            Self::Circle(_) | Self::Ellipse(_) => (0.0, TAU),
            Self::Nurbs(n) => {
                let r = n.parameter_range();
                (r.start, r.end)
            }
        }
    }

    /// True for a closed curve: a circle, an ellipse, or a spline whose ends meet.
    fn closed(&self) -> bool {
        match self {
            Self::Circle(_) | Self::Ellipse(_) => true,
            Self::Nurbs(_) => {
                let (lo, hi) = self.domain();
                self.point(lo).distance_to(self.point(hi)) <= Tolerance::GLOBAL.equal_point
            }
            _ => false,
        }
    }

    /// The point and the first derivative at `t` (inside the domain).
    fn eval(&self, t: f64) -> (Point3, Vector3) {
        match self {
            Self::Line(l) => (l.start() + l.direction() * t, l.direction()),
            Self::Arc(a) => {
                let u = a.reference_vector();
                let v = a.normal().cross(u);
                on_ellipse(
                    a.center(),
                    u,
                    v,
                    a.radius(),
                    a.radius(),
                    a.start_angle() + t,
                )
            }
            Self::Circle(c) => {
                let u = c.reference_vector();
                let v = c.normal().cross(u);
                on_ellipse(c.center(), u, v, c.radius(), c.radius(), t)
            }
            Self::Ellipse(e) => {
                let u = e.major_axis();
                let v = e.normal().cross(u);
                on_ellipse(e.center(), u, v, e.major_radius(), e.minor_radius(), t)
            }
            Self::EllipticalArc(e) => {
                let u = e.major_axis();
                let v = e.normal().cross(u);
                on_ellipse(
                    e.center(),
                    u,
                    v,
                    e.major_radius(),
                    e.minor_radius(),
                    e.start_angle() + t,
                )
            }
            Self::Nurbs(n) => {
                let d = n.eval_at(t, 1);
                (
                    Point3::new(d[0][0], d[0][1], d[0][2]),
                    Vector3::new(d[1][0], d[1][1], d[1][2]),
                )
            }
        }
    }

    fn point(&self, t: f64) -> Point3 {
        self.eval(t).0
    }

    /// The parameter of the point of the curve nearest `p` (for a pick beyond an open
    /// arc's ends, the signed offset from the nearer end; for a line, the unclamped
    /// projection).
    fn param_of(&self, p: Point3) -> f64 {
        match self {
            Self::Line(l) => {
                let d = l.direction();
                (p - l.start()).dot(d) / d.dot(d)
            }
            Self::Arc(a) => {
                let u = a.reference_vector();
                let v = a.normal().cross(u);
                let angle = angle_on(a.center(), u, v, a.radius(), a.radius(), p);
                arc_offset(angle, a.start_angle(), a.sweep())
            }
            Self::Circle(c) => {
                let u = c.reference_vector();
                let v = c.normal().cross(u);
                angle_on(c.center(), u, v, c.radius(), c.radius(), p).rem_euclid(TAU)
            }
            Self::Ellipse(e) => {
                let u = e.major_axis();
                let v = e.normal().cross(u);
                angle_on(e.center(), u, v, e.major_radius(), e.minor_radius(), p).rem_euclid(TAU)
            }
            Self::EllipticalArc(e) => {
                let u = e.major_axis();
                let v = e.normal().cross(u);
                let angle = angle_on(e.center(), u, v, e.major_radius(), e.minor_radius(), p);
                arc_offset(angle, e.start_angle(), e.sweep())
            }
            Self::Nurbs(n) => n.closest_parameter(p),
        }
    }

    /// The full circle of a circular shape.
    fn circle(&self) -> Option<Circle3D> {
        match self {
            Self::Circle(c) => Some(*c),
            Self::Arc(a) => Circle3D::create_proper(a.center(), a.normal(), a.radius()).ok(),
            _ => None,
        }
    }

    /// The parameter of `p` when `p` lies on the curve (within the point tolerance).
    fn param_on(&self, p: Point3) -> Option<f64> {
        let t = self.param_of(p);
        let (lo, hi) = self.domain();
        let tol = Tolerance::GLOBAL.equal_point;
        let t = if t < lo - tol || t > hi + tol {
            return None;
        } else {
            t.clamp(lo, hi)
        };
        (self.point(t).distance_to(p) <= tol * 10.0).then_some(t)
    }

    /// `SAMPLES + 1` evenly spaced parameters and their points.
    fn samples(&self) -> Vec<(f64, Point3)> {
        let (lo, hi) = self.domain();
        (0..=SAMPLES)
            .map(|i| {
                let t = lo + (hi - lo) * (i as f64 / SAMPLES as f64);
                (t, self.point(t))
            })
            .collect()
    }

    /// `t` brought back into the domain: wrapped on a closed curve, clamped otherwise.
    fn settle(&self, t: f64) -> f64 {
        let (lo, hi) = self.domain();
        if self.closed() {
            lo + (t - lo).rem_euclid(hi - lo)
        } else {
            t.clamp(lo, hi)
        }
    }
}

/// A point of the carrier of `g` (the infinite line of a line, the full circle of an arc,
/// the full ellipse of an elliptical arc, the curve itself otherwise) nearest `p`; `None`
/// when the curve has no parametric form.
pub(crate) fn nearest_on_carrier(g: &CurveGeometry, p: Point3) -> Option<Point3> {
    let shape = match Shape::of(g)? {
        Shape::Line(l) => {
            let d = l.direction();
            let len2 = d.dot(d);
            if len2 == 0.0 {
                return Some(l.start());
            }
            return Some(l.start() + d * ((p - l.start()).dot(d) / len2));
        }
        Shape::Arc(a) => {
            Shape::Circle(Circle3D::create_by_center(a.center(), a.normal(), a.radius()).ok()?)
        }
        Shape::EllipticalArc(e) => Shape::Ellipse(
            Ellipse3D::create(
                e.center(),
                e.normal(),
                e.major_axis(),
                e.major_radius(),
                e.minor_radius(),
            )
            .ok()?,
        ),
        other => other,
    };
    let (mut t, best) = shape
        .samples()
        .into_iter()
        .min_by(|a, b| a.1.distance_to(p).total_cmp(&b.1.distance_to(p)))?;
    // Newton steps on (P(t) − p)·P'(t) = 0 with a central-difference second derivative.
    for _ in 0..NEWTON_STEPS {
        let (q, d1) = shape.eval(t);
        let h = 1e-6 * (shape.domain().1 - shape.domain().0).max(1.0);
        let d2 =
            (shape.eval(shape.settle(t + h)).1 - shape.eval(shape.settle(t - h)).1) / (2.0 * h);
        let f = (q - p).dot(d1);
        let df = d1.dot(d1) + (q - p).dot(d2);
        if df.abs() <= f64::MIN_POSITIVE {
            break;
        }
        let next = shape.settle(t - f / df);
        if (next - t).abs() <= 1e-15 {
            t = next;
            break;
        }
        t = next;
    }
    let q = shape.point(t);
    Some(if q.distance_to(p) <= best.distance_to(p) {
        q
    } else {
        best
    })
}

/// The crossing parameters of two segments in the sketch X-Y plane, slightly widened so a
/// crossing on a shared sample is not lost between neighbours.
fn segment_crossing(a0: Point3, a1: Point3, b0: Point3, b1: Point3) -> Option<(f64, f64)> {
    let (rx, ry) = (a1.x - a0.x, a1.y - a0.y);
    let (sx, sy) = (b1.x - b0.x, b1.y - b0.y);
    let den = rx * sy - ry * sx;
    if den == 0.0 {
        return None;
    }
    let (qx, qy) = (b0.x - a0.x, b0.y - a0.y);
    let s = (qx * sy - qy * sx) / den;
    let u = (qx * ry - qy * rx) / den;
    let slack = 1e-6;
    ((-slack..=1.0 + slack).contains(&s) && (-slack..=1.0 + slack).contains(&u)).then_some((s, u))
}

/// Refine a crossing of `a` and `b` from the seed `(t, u)` with Newton steps in the sketch
/// X-Y plane; the result must meet in 3D within the point tolerance.
fn refine(a: &Shape, b: &Shape, mut t: f64, mut u: f64) -> Option<(f64, f64)> {
    for _ in 0..NEWTON_STEPS {
        let (pa, da) = a.eval(t);
        let (pb, db) = b.eval(u);
        let (fx, fy) = (pa.x - pb.x, pa.y - pb.y);
        if fx.hypot(fy) <= 1e-15 * (1.0 + pa.x.abs().max(pa.y.abs())) {
            break;
        }
        let det = db.x * da.y - da.x * db.y;
        if !det.is_finite() || det.abs() <= f64::EPSILON * da.length() * db.length() {
            return None;
        }
        let dt = (fx * db.y - db.x * fy) / det;
        let du = (da.y * fx - da.x * fy) / det;
        t = a.settle(t + dt);
        u = b.settle(u + du);
    }
    (a.point(t).distance_to(b.point(u)) <= Tolerance::GLOBAL.equal_point).then_some((t, u))
}

/// The parameters on `target` where `cutter` crosses it.
fn crossings(target: &Shape, cutter: &Shape) -> Vec<f64> {
    match (target, cutter) {
        (Shape::Line(l1), Shape::Line(l2)) => line_line_param(l1, l2).into_iter().collect(),
        (Shape::Line(l), c) if c.circle().is_some() => {
            let circle = c.circle().expect("checked");
            line_circle_params(l, &circle)
                .into_iter()
                .filter(|&t| cutter.param_on(l.start() + l.direction() * t).is_some())
                .collect()
        }
        (t, Shape::Line(l)) if t.circle().is_some() => {
            let circle = t.circle().expect("checked");
            line_circle_params(l, &circle)
                .into_iter()
                .filter_map(|u| target.param_on(l.start() + l.direction() * u))
                .collect()
        }
        (t, c) if t.circle().is_some() && c.circle().is_some() => {
            let (c1, c2) = (t.circle().expect("checked"), c.circle().expect("checked"));
            circle_circle_intersections(&c1, &c2)
                .into_iter()
                .filter(|p| cutter.param_on(*p).is_some())
                .filter_map(|p| target.param_on(p))
                .collect()
        }
        _ => {
            let (sa, sb) = (target.samples(), cutter.samples());
            let mut out = Vec::new();
            for wa in sa.windows(2) {
                for wb in sb.windows(2) {
                    let Some((s, u)) = segment_crossing(wa[0].1, wa[1].1, wb[0].1, wb[1].1) else {
                        continue;
                    };
                    let t0 = wa[0].0 + (wa[1].0 - wa[0].0) * s;
                    let u0 = wb[0].0 + (wb[1].0 - wb[0].0) * u;
                    if let Some((t, _)) = refine(target, cutter, t0, u0) {
                        out.push(t);
                    }
                }
            }
            out
        }
    }
}

/// The geometry of the target between `t0` and `t1`; on a closed curve `t1` may pass the
/// end of the domain, and the piece then runs through the seam.
fn piece(
    original: &CurveGeometry,
    shape: &Shape,
    t0: f64,
    t1: f64,
) -> Result<CurveGeometry, SketchError> {
    let (lo, hi) = shape.domain();
    Ok(match shape {
        Shape::Line(_) => CurveGeometry::Line(SketchLine::new(shape.point(t0), shape.point(t1))),
        Shape::Arc(a) => CurveGeometry::Arc(
            Arc3D::create_proper(
                a.center(),
                a.normal(),
                a.reference_vector(),
                a.radius(),
                a.start_angle() + t0,
                a.start_angle() + t1,
            )
            .map_err(|_| failed())?,
        ),
        Shape::Circle(c) => CurveGeometry::Arc(
            Arc3D::create_proper(
                c.center(),
                c.normal(),
                c.reference_vector(),
                c.radius(),
                t0,
                t1,
            )
            .map_err(|_| failed())?,
        ),
        Shape::Ellipse(e) => CurveGeometry::EllipticalArc(
            EllipticalArc3D::create_proper(
                e.center(),
                e.normal(),
                e.major_axis(),
                e.major_radius(),
                e.minor_radius(),
                t0,
                t1,
            )
            .map_err(|_| failed())?,
        ),
        Shape::EllipticalArc(e) => CurveGeometry::EllipticalArc(
            EllipticalArc3D::create_proper(
                e.center(),
                e.normal(),
                e.major_axis(),
                e.major_radius(),
                e.minor_radius(),
                e.start_angle() + t0,
                e.start_angle() + t1,
            )
            .map_err(|_| failed())?,
        ),
        Shape::Nurbs(n) => {
            let sub = if t1 <= hi {
                n.extract(t0, t1).map_err(|_| failed())?
            } else {
                let head = n.extract(t0, hi).map_err(|_| failed())?;
                let tail = n.extract(lo, t1 - (hi - lo)).map_err(|_| failed())?;
                head.merge(&tail)
            };
            spline_geometry(original, &sub)?
        }
    })
}

/// A spline piece in the original's kind.
fn spline_geometry(
    original: &CurveGeometry,
    sub: &NurbsCurve3,
) -> Result<CurveGeometry, SketchError> {
    let degree = u32::try_from(sub.degree()).map_err(|_| failed())?;
    Ok(match original {
        CurveGeometry::Conic { .. } => {
            // A piece of a single-segment rational quadratic is one again: normalise the end
            // weights to 1 and read rho from the middle weight.
            let (cps, w) = (sub.control_points(), sub.weights().ok_or_else(failed)?);
            if cps.len() != 3 || w.len() != 3 || w[0] <= 0.0 || w[2] <= 0.0 {
                return Err(failed());
            }
            let mid = w[1] / (w[0] * w[2]).sqrt();
            let rho = mid / (1.0 + mid);
            let nurbs = conic_nurbs(cps[0], cps[1], cps[2], rho).map_err(|_| failed())?;
            CurveGeometry::Conic {
                nurbs,
                rho,
                control_points: cps.to_vec(),
            }
        }
        CurveGeometry::ControlPointSpline { .. } => CurveGeometry::ControlPointSpline {
            degree,
            control_points: sub.control_points().to_vec(),
            knots: sub.knots().to_vec(),
        },
        _ => CurveGeometry::FixedSpline {
            degree,
            control_points: sub.control_points().to_vec(),
            knots: sub.knots().to_vec(),
            weights: sub.weights(),
            fit_points: Vec::new(),
        },
    })
}

/// The kind of a trimmed piece: a closed circle or ellipse leaves an arc.
fn piece_kind(kind: CurveKind) -> CurveKind {
    match kind {
        CurveKind::Circle => CurveKind::Arc,
        CurveKind::Ellipse => CurveKind::EllipticalArc,
        k => k,
    }
}

/// True for the kinds that case (a) modifies in place.
fn modified_in_place(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Line | CurveKind::Arc | CurveKind::EllipticalArc
    )
}

/// One planned replacement: the piece geometry and the cutters at its two ends.
struct Piece {
    geometry: CurveGeometry,
    cutters: Vec<EntityId>,
}

impl Sketch {
    /// The target curve with new geometry and the sketch points of the original that
    /// still sit on its defining points.
    fn trimmed_curve(
        &self,
        original: &SketchCurve,
        kind: CurveKind,
        geometry: CurveGeometry,
    ) -> SketchCurve {
        let feats = features(&geometry);
        let refs = original
            .point_refs
            .iter()
            .copied()
            .filter(|r| match self.entity_by_id(*r) {
                Some(SketchEntity::Point(p)) => feats
                    .iter()
                    .any(|f| f.distance_to(p.point) <= Tolerance::GLOBAL.equal_point),
                _ => false,
            })
            .collect();
        let mut curve = original.clone();
        curve.kind = kind;
        curve.curve = geometry;
        curve.point_refs = refs;
        curve
    }

    /// `SketchCurve::trim(segmentPoint, createConstraints)` — spec §7.2; see the `trim`
    /// module for the cases and constraints. A non-finite pick, an unknown or non-curve
    /// target, and a trim that would need a fitted spline's geometry fail with code 3
    /// before any edit.
    pub fn trim(
        &mut self,
        curve_id: EntityId,
        segment_point: Point3,
        create_constraints: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        if !all_finite(segment_point) {
            return Err(SketchError::InvalidArgument("segmentPoint"));
        }
        let Some(SketchEntity::Curve(original)) = self.entity_by_id(curve_id).cloned() else {
            return Err(SketchError::InvalidArgument("curve"));
        };
        let shape = Shape::of(&original.curve).ok_or_else(unsupported)?;
        let mut boundaries: Vec<(f64, EntityId)> = Vec::new();
        for other in self.iter() {
            let SketchEntity::Curve(c) = other else {
                continue;
            };
            if c.id == curve_id {
                continue;
            }
            let cutter = Shape::of(&c.curve).ok_or_else(unsupported)?;
            boundaries.extend(crossings(&shape, &cutter).into_iter().map(|t| (t, c.id)));
        }
        let index = self
            .entity_index(curve_id)
            .ok_or(SketchError::InvalidArgument("curve"))?;
        let zero_length = matches!(&original.curve, CurveGeometry::Line(l) if l.direction().dot(l.direction()) <= 0.0);
        if boundaries.is_empty() || zero_length {
            // Case (e): no intersections — deleted, empty collection.
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        let tol = Tolerance::GLOBAL.equal_point;
        let (lo, hi) = shape.domain();
        let pick = shape.param_of(segment_point);
        let kind = original.kind;
        if shape.closed() {
            // Case (c): the cyclic interval containing the pick is removed; the kept piece
            // runs from the interval's end boundary round to its start boundary. A pick on
            // a boundary belongs to the interval starting there.
            let period = hi - lo;
            let mut cuts: Vec<(f64, EntityId)> = boundaries
                .iter()
                .map(|(t, c)| (lo + (t - lo).rem_euclid(period), *c))
                .collect();
            cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut bounds = dedupe_boundaries(cuts);
            if bounds.len() >= 2 {
                let (first, _) = bounds[0];
                let (last, _) = *bounds.last().expect("non-empty");
                if (period - (last - first)).abs() <= tol {
                    bounds.pop();
                }
            }
            if bounds.len() < 2 {
                // A single cut or a tangent touch: the degenerate choice (registered) —
                // deleted, empty collection.
                self.remove_entity_at(index);
                return Ok(vec![]);
            }
            let n = bounds.len();
            let pick = lo + (pick - lo).rem_euclid(period);
            let cut = (0..n)
                .find(|&i| {
                    let start = bounds[i].0;
                    if i + 1 < n {
                        pick >= start && pick < bounds[i + 1].0
                    } else {
                        pick >= start || pick < bounds[0].0
                    }
                })
                .unwrap_or(n - 1);
            let (a0, c0) = bounds[cut];
            let (a1, c1) = bounds[(cut + 1) % n];
            let end = if a0 >= a1 { a0 } else { a0 + period };
            let geometry = piece(&original.curve, &shape, a1, end)?;
            let replacement = self.trimmed_curve(&original, piece_kind(kind), geometry);
            self.remove_entity_at(index);
            let new_id = self.push_trimmed(replacement);
            if create_constraints {
                for cutter in [c1, c0] {
                    self.constraints.push(GeometricConstraint::Coincident {
                        first: new_id,
                        second: cutter,
                    });
                }
            }
            return Ok(vec![new_id]);
        }
        // Open curves: the boundaries on the domain, sorted and deduplicated.
        let mut sorted: Vec<(f64, EntityId)> = boundaries
            .into_iter()
            .filter(|(t, _)| *t >= lo - tol && *t <= hi + tol)
            .map(|(t, c)| (t.clamp(lo, hi), c))
            .collect();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
        let bounds = dedupe_boundaries(sorted);
        if bounds.is_empty() {
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        let first = bounds[0];
        let last = *bounds.last().expect("non-empty");
        // The kept ranges and the cutters at their cut ends.
        let mut pieces: Vec<Piece> = Vec::new();
        if pick <= first.0 {
            if hi - first.0 > tol {
                pieces.push(Piece {
                    geometry: piece(&original.curve, &shape, first.0, hi)?,
                    cutters: vec![first.1],
                });
            }
        } else if pick >= last.0 {
            if last.0 - lo > tol {
                pieces.push(Piece {
                    geometry: piece(&original.curve, &shape, lo, last.0)?,
                    cutters: vec![last.1],
                });
            }
        } else {
            let below = bounds
                .iter()
                .rev()
                .find(|(t, _)| *t <= pick)
                .copied()
                .unwrap_or(first);
            let above = bounds
                .iter()
                .find(|(t, _)| *t >= pick)
                .copied()
                .unwrap_or(last);
            let mut out = Vec::new();
            if below.0 > lo + tol {
                out.push(Piece {
                    geometry: piece(&original.curve, &shape, lo, below.0)?,
                    cutters: vec![below.1],
                });
            }
            if above.0 < hi - tol {
                out.push(Piece {
                    geometry: piece(&original.curve, &shape, above.0, hi)?,
                    cutters: vec![above.1],
                });
            }
            return Ok(self.replace_with_pieces(index, &original, out, create_constraints));
        }
        if pieces.is_empty() {
            // The whole curve lies in the removed segment.
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        if modified_in_place(kind) {
            // Case (a): the original keeps the remaining portion.
            let piece = pieces.into_iter().next().expect("one piece");
            let kept = self.trimmed_curve(&original, kind, piece.geometry);
            self.entities[index] = SketchEntity::Curve(kept);
            if create_constraints {
                for cutter in piece.cutters {
                    self.constraints.push(GeometricConstraint::Coincident {
                        first: curve_id,
                        second: cutter,
                    });
                }
            }
            return Ok(vec![curve_id]);
        }
        // Case (d): a spline or conic end cut deletes the original and returns a new curve.
        Ok(self.replace_with_pieces(index, &original, pieces, create_constraints))
    }

    /// Delete the target at `index` and add `pieces` in its place, with the middle-cut
    /// constraints (module rules).
    fn replace_with_pieces(
        &mut self,
        index: usize,
        original: &SketchCurve,
        pieces: Vec<Piece>,
        create_constraints: bool,
    ) -> Vec<EntityId> {
        let kind = original.kind;
        let planned: Vec<(SketchCurve, Vec<EntityId>)> = pieces
            .into_iter()
            .map(|p| (self.trimmed_curve(original, kind, p.geometry), p.cutters))
            .collect();
        self.remove_entity_at(index);
        let mut out = Vec::new();
        let mut cutters = Vec::new();
        for (curve, c) in planned {
            out.push(self.push_trimmed(curve));
            cutters.push(c);
        }
        if create_constraints {
            match (out.as_slice(), kind) {
                ([l, r], CurveKind::Line) => {
                    self.constraints.push(GeometricConstraint::Collinear {
                        first: *l,
                        second: *r,
                    })
                }
                ([l, r], CurveKind::Arc) => {
                    self.constraints.push(GeometricConstraint::Concentric {
                        first: *l,
                        second: *r,
                    })
                }
                _ => {
                    for (id, cs) in out.iter().zip(&cutters) {
                        for c in cs {
                            self.constraints.push(GeometricConstraint::Coincident {
                                first: *id,
                                second: *c,
                            });
                        }
                    }
                }
            }
        }
        out
    }

    /// Add a trimmed piece under a new id.
    fn push_trimmed(&mut self, mut curve: SketchCurve) -> EntityId {
        let id = self.alloc();
        curve.id = id;
        curve.name = None;
        self.entities.push(SketchEntity::Curve(curve));
        id
    }
}
