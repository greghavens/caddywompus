//! `SketchCurve::trim` and `SketchCurve::split` (§7.2).
//!
//! Every curve kind takes part, as target and as cutter: lines, arcs, circles, ellipses,
//! elliptical arcs, conics and splines (a fitted spline through the cubic interpolating its
//! fit points). Line, arc and circle pairs intersect in closed form; every other pair is
//! sampled and the crossings are refined with Newton steps on both curves.
//!
//! Trim removes the segment around the pick, bounded by the crossings with every other
//! curve of the sketch:
//! - an end cut (the pick before the first or after the last crossing) shortens a line, arc
//!   or elliptical arc in place and returns it; a conic or spline is replaced by a new curve,
//!   which is returned;
//! - a middle cut deletes the curve and returns the piece before and the piece after the
//!   removed segment; the second piece of an arc gets its own centre point;
//! - a closed curve (circle, ellipse, closed spline) cut at two or more crossings is replaced
//!   by the piece running from the end of the removed interval round to its start;
//! - a curve with no crossing, or a closed curve with a single one, is deleted and the result
//!   is empty; a pick on a crossing fails with code 3.
//!
//! Each cut end gets a boundary point: an existing ordinary sketch point there, or a new
//! one. With `createConstraints` every new boundary point is tied to the curve that cut it
//! with a coincident constraint, and the two pieces of a middle cut are tied by a collinear
//! (lines) or concentric (arcs) constraint. Pieces copy the original's construction flag (and
//! a line's centerline flag) and keep the original's points that still sit on their
//! defining points. All replacement geometry is built before the sketch changes.

use std::f64::consts::TAU;

use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D, NurbsCurve3};
use cw_math::{Point3, Tolerance, Vector3};

use crate::constraints::GeometricConstraint;
use crate::entity::{
    CurveGeometry, CurveKind, EntityId, FitCondition, SketchCurve, SketchEntity, SketchLine,
};
use crate::error::SketchError;
use crate::sketch::{
    Sketch, all_finite, circle_circle_intersections, conic_nurbs, dedupe_boundaries,
    line_circle_params, line_line_param,
};
use crate::solve::features;
use crate::spline_fit::{fit_parameters, fitted_spline_curve, handle_tangent_on, piece_on_unit};

/// The distance within which a split or cut point lies on a curve, and within which an
/// existing sketch point is reused as a boundary point (cm).
const CUT_TOL: f64 = 1e-6;

/// The parameter distance within which a fit point counts as lying at a cut.
const PARAM_TOL: f64 = 1e-6;

/// Segments per curve in the sampled intersection search.
const SAMPLES: usize = 256;

/// Newton iterations allowed to refine one sampled crossing.
const NEWTON_STEPS: usize = 60;

fn failed() -> SketchError {
    SketchError::InvalidGeometry("trim_failed")
}

/// A sketch curve in parametric form.
#[derive(Clone, Debug)]
pub(crate) enum Shape {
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
    pub(crate) fn of(g: &CurveGeometry) -> Option<Self> {
        Some(match g {
            CurveGeometry::Line(l) => Self::Line(*l),
            CurveGeometry::Arc(a) => Self::Arc(*a),
            CurveGeometry::Circle(c) => Self::Circle(*c),
            CurveGeometry::Ellipse(e) => Self::Ellipse(*e),
            CurveGeometry::EllipticalArc(e) => Self::EllipticalArc(*e),
            CurveGeometry::Conic { nurbs, .. } => Self::Nurbs(nurbs.clone()?),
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
            CurveGeometry::FittedSpline { .. } => Self::Nurbs(fitted_spline_curve(g)?),
        })
    }

    /// The parameter interval.
    pub(crate) fn domain(&self) -> (f64, f64) {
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
    pub(crate) fn closed(&self) -> bool {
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
    pub(crate) fn eval(&self, t: f64) -> (Point3, Vector3) {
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

    pub(crate) fn point(&self, t: f64) -> Point3 {
        self.eval(t).0
    }

    /// The curvature vector at `t`: towards the centre of curvature, of length the
    /// curvature (zero on a line or where the curve does not move).
    pub(crate) fn curvature(&self, t: f64) -> Vector3 {
        let (p, d1) = self.eval(t);
        let d2 = match self {
            Self::Line(_) => return Vector3::ZERO,
            Self::Arc(a) => a.center() - p,
            Self::Circle(c) => c.center() - p,
            Self::Ellipse(e) => e.center() - p,
            Self::EllipticalArc(e) => e.center() - p,
            Self::Nurbs(n) => {
                let d = n.eval_mapped(n.map_parameter(t), 2)[2];
                Vector3::new(d[0], d[1], d[2])
            }
        };
        let speed2 = d1.dot(d1);
        if speed2 <= 0.0 {
            return Vector3::ZERO;
        }
        (d2 - d1 * (d2.dot(d1) / speed2)) * (1.0 / speed2)
    }

    /// The point and the first derivative at `t`, which may lie beyond the domain: the
    /// analytic curves continue along their own geometry and a spline extends its end pieces.
    pub(crate) fn eval_extended(&self, t: f64) -> (Point3, Vector3) {
        match self {
            Self::Nurbs(n) => {
                let d = n.eval_mapped(n.evaluation_parameter(t), 1);
                (
                    Point3::new(d[0][0], d[0][1], d[0][2]),
                    Vector3::new(d[1][0], d[1][1], d[1][2]),
                )
            }
            _ => self.eval(t),
        }
    }

    /// The parameter of the point of the curve itself nearest `p`: wrapped into the domain
    /// on a closed curve, the nearer end beyond an open curve's ends.
    pub(crate) fn nearest_param(&self, p: Point3) -> f64 {
        let (center, u, v, a, b, start) = match self {
            Self::Ellipse(e) => (
                e.center(),
                e.major_axis(),
                e.normal().cross(e.major_axis()),
                e.major_radius(),
                e.minor_radius(),
                0.0,
            ),
            Self::EllipticalArc(e) => (
                e.center(),
                e.major_axis(),
                e.normal().cross(e.major_axis()),
                e.major_radius(),
                e.minor_radius(),
                e.start_angle(),
            ),
            _ => return self.settle(self.param_of(p)),
        };
        // The eccentric angle is not the nearest point of an ellipse: take the best of
        // evenly spaced parameters and refine it with Newton steps on (P − p)·P′ = 0,
        // P″ = c − P.
        let (lo, hi) = self.domain();
        let dist = |t: f64| self.point(t).distance_to(p);
        let mut t = (0..=64)
            .map(|i| lo + (hi - lo) * (f64::from(i) / 64.0))
            .min_by(|x, y| dist(*x).total_cmp(&dist(*y)))
            .unwrap_or(lo);
        for _ in 0..NEWTON_STEPS {
            let (q, d1) = on_ellipse(center, u, v, a, b, start + t);
            let f = (q - p).dot(d1);
            let fp = d1.dot(d1) + (q - p).dot(center - q);
            if fp <= 0.0 || !fp.is_finite() {
                break;
            }
            let step = f / fp;
            let next = self.settle(t - step);
            if dist(next) > dist(t) {
                break;
            }
            t = next;
            if step.abs() <= 1e-15 {
                break;
            }
        }
        t
    }

    /// The parameter of the point of the curve nearest `p` (for a pick beyond an open
    /// arc's ends, the signed offset from the nearer end; for a line, the unclamped
    /// projection).
    pub(crate) fn param_of(&self, p: Point3) -> f64 {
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
pub(crate) fn crossings(target: &Shape, cutter: &Shape) -> Vec<f64> {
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
pub(crate) fn piece(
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
            let nurbs = Some(conic_nurbs(cps[0], cps[1], cps[2], rho).ok_or_else(failed)?);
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

/// True for the kinds an end cut or a split shortens in place.
fn modified_in_place(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Line | CurveKind::Arc | CurveKind::EllipticalArc
    )
}

/// True for the spline kinds, which a split or trim replaces by new curves.
fn is_spline(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::ControlPointSpline | CurveKind::FittedSpline | CurveKind::FixedSpline
    )
}

/// True for the curve kinds whose first defining point is a centre.
fn has_centre(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Arc | CurveKind::Circle | CurveKind::Ellipse | CurveKind::EllipticalArc
    )
}

/// One planned piece: its geometry, the boundary points at its cut ends and whether it keeps
/// the original's centre point.
struct Piece {
    geometry: CurveGeometry,
    cut_ends: Vec<Boundary>,
    keep_centre: bool,
}

/// A cut position on the target and the curve that produced it (`None` for a split).
#[derive(Clone, Copy, Debug)]
struct Boundary {
    position: Point3,
    cutter: Option<EntityId>,
}

/// The geometry of a fitted spline's piece between `t0` and `t1`: the exact part of the
/// spline's curve, reparameterised onto [0, 1]. Its fit points are the original fit points
/// on [t0, t1] (within the parameter tolerance), with the points at `t0` and `t1` added
/// where no fit point lies; the conditions of the kept fit points carry over, and each
/// added point gets a tangent condition equal to the piece's own tangent there.
fn fitted_piece(original: &CurveGeometry, t0: f64, t1: f64) -> Option<CurveGeometry> {
    let CurveGeometry::FittedSpline {
        degree,
        fit_points,
        conditions,
        ..
    } = original
    else {
        return None;
    };
    let full = fitted_spline_curve(original)?;
    let params = fit_parameters(fit_points)?;
    let piece = piece_on_unit(&full, t0, t1)?;
    let at = |t: f64| {
        let d = full.eval_mapped(full.map_parameter(t), 0)[0];
        Point3::new(d[0], d[1], d[2])
    };
    // The piece's fit points and where they lie on it.
    let on_piece = |u: f64| ((u - t0) / (t1 - t0)).clamp(0.0, 1.0);
    let mut points = Vec::new();
    let mut piece_params = Vec::new();
    let mut kept = Vec::new();
    let mut added = Vec::new();
    for (i, (p, u)) in fit_points.iter().zip(&params).enumerate() {
        if *u >= t0 - PARAM_TOL && *u <= t1 + PARAM_TOL {
            if points.is_empty() && *u > t0 + PARAM_TOL {
                added.push(0);
                points.push(at(t0));
                piece_params.push(0.0);
            }
            for c in conditions.iter().filter(|c| c.index == i) {
                kept.push(FitCondition {
                    index: points.len(),
                    ..*c
                });
            }
            points.push(*p);
            piece_params.push(on_piece(*u));
        }
    }
    if points.is_empty() {
        added.push(0);
        points.push(at(t0));
        piece_params.push(0.0);
    }
    let last_u = params
        .iter()
        .copied()
        .rfind(|u| *u >= t0 - PARAM_TOL && *u <= t1 + PARAM_TOL);
    if last_u.is_none_or(|u| u < t1 - PARAM_TOL) {
        added.push(points.len());
        points.push(at(t1));
        piece_params.push(1.0);
    }
    for index in added {
        if kept.iter().all(|c| c.index != index) {
            kept.push(FitCondition {
                index,
                tangent: handle_tangent_on(&points, &piece_params, &piece, index)?,
                curvature: None,
            });
        }
    }
    kept.sort_by_key(|c| c.index);
    Some(CurveGeometry::FittedSpline {
        degree: *degree,
        fit_points: points,
        conditions: kept,
        curve: Some(piece),
    })
}

/// The geometry of the target between `t0` and `t1` in the target's own family.
fn cut_piece(
    original: &CurveGeometry,
    shape: &Shape,
    t0: f64,
    t1: f64,
) -> Result<CurveGeometry, SketchError> {
    match original {
        CurveGeometry::FittedSpline { .. } => fitted_piece(original, t0, t1).ok_or_else(failed),
        _ => piece(original, shape, t0, t1),
    }
}

impl Sketch {
    /// An ordinary SketchPoint of this sketch (not reference or projected geometry) within
    /// the cut tolerance of `p`, which a cut reuses as its boundary point.
    fn reusable_point_at(&self, p: Point3) -> Option<EntityId> {
        self.iter().find_map(|e| match e {
            SketchEntity::Point(q)
                if !q.is_reference && !q.is_projected && q.point.distance_to(p) <= CUT_TOL =>
            {
                Some(q.id)
            }
            _ => None,
        })
    }

    /// The boundary point at `p`: an existing ordinary point there, or a new one. The flag
    /// is true for a new point.
    fn boundary_point(&mut self, p: Point3) -> (EntityId, bool) {
        match self.reusable_point_at(p) {
            Some(id) => (id, false),
            None => (self.add_raw_point(p), true),
        }
    }

    /// The point references of a piece of `original` with `geometry`: a boundary point at a
    /// cut end, the original's point at an unchanged defining point (its centre only when
    /// `keep_centre`), a new point otherwise.
    pub(crate) fn piece_refs(
        &mut self,
        original: &SketchCurve,
        geometry: &CurveGeometry,
        ends: &[(Point3, EntityId)],
        keep_centre: bool,
    ) -> Vec<EntityId> {
        let centre_slot = has_centre(original.kind);
        let mut refs = Vec::new();
        for (i, f) in features(geometry).into_iter().enumerate() {
            if let Some((_, id)) = ends.iter().find(|(q, _)| q.distance_to(f) <= CUT_TOL) {
                refs.push(*id);
                continue;
            }
            let reuse = !(centre_slot && i == 0 && !keep_centre);
            let existing = reuse
                .then(|| {
                    original.point_refs.iter().copied().find(|r| {
                        matches!(self.entity_by_id(*r),
                            Some(SketchEntity::Point(p)) if p.point.distance_to(f) <= CUT_TOL)
                    })
                })
                .flatten();
            refs.push(existing.unwrap_or_else(|| self.add_raw_point(f)));
        }
        refs
    }

    /// A new curve for a piece of `original`: fresh flags except the copied line style.
    fn push_piece(
        &mut self,
        original: &SketchCurve,
        kind: CurveKind,
        geometry: CurveGeometry,
        refs: Vec<EntityId>,
    ) -> EntityId {
        let id = self.alloc();
        let mut curve = SketchCurve::fresh(id, kind, geometry, refs);
        curve.is_construction = original.is_construction;
        curve.is_centerline = original.is_centerline && kind == CurveKind::Line;
        curve.ellipse_axes_swapped = original.ellipse_axes_swapped;
        self.entities.push(SketchEntity::Curve(curve));
        id
    }

    /// Commit planned pieces: the boundary points first (reused or new, with a coincident
    /// to the cutter for each new one when `create_constraints`), then each piece — in place
    /// over the original when `in_place` (only for a single piece), otherwise as new curves
    /// with the original deleted. Returns the new curves (empty for an in-place edit).
    fn commit_pieces(
        &mut self,
        original: &SketchCurve,
        kind: CurveKind,
        pieces: Vec<Piece>,
        in_place: bool,
        create_constraints: bool,
    ) -> Vec<EntityId> {
        let mut ends: Vec<(Point3, EntityId)> = Vec::new();
        for piece in &pieces {
            for b in &piece.cut_ends {
                if ends
                    .iter()
                    .any(|(q, _)| q.distance_to(b.position) <= CUT_TOL)
                {
                    continue;
                }
                let (id, created) = self.boundary_point(b.position);
                ends.push((b.position, id));
                if created
                    && create_constraints
                    && let Some(cutter) = b.cutter
                {
                    self.constraints.push(GeometricConstraint::Coincident {
                        first: id,
                        second: cutter,
                    });
                }
            }
        }
        let mut out = Vec::new();
        if in_place {
            let piece = pieces.into_iter().next().expect("one piece");
            let refs = self.piece_refs(original, &piece.geometry, &ends, true);
            if let Some(index) = self.entity_index(original.id)
                && let SketchEntity::Curve(c) = &mut self.entities[index]
            {
                c.kind = kind;
                c.curve = piece.geometry;
                c.point_refs = refs;
            }
            return out;
        }
        for piece in pieces {
            let refs = self.piece_refs(original, &piece.geometry, &ends, piece.keep_centre);
            out.push(self.push_piece(original, kind, piece.geometry, refs));
        }
        if let Some(index) = self.entity_index(original.id) {
            self.remove_entity_at(index);
        }
        out
    }

    /// Move the constraints on `original` onto the piece they touch: a point-on-curve
    /// coincident to the piece nearest its point, any other constraint to the piece sharing
    /// a point with its other entities (the first piece when none does).
    fn reattach_constraints(&mut self, original: EntityId, pieces: &[EntityId]) {
        let refs_of = |s: &Self, id: EntityId| -> Vec<EntityId> {
            match s.entity_by_id(id) {
                Some(SketchEntity::Curve(c)) => c.point_refs.clone(),
                Some(SketchEntity::Point(_)) => vec![id],
                _ => Vec::new(),
            }
        };
        let mut moved = Vec::new();
        for c in &self.constraints {
            if !c.entities().contains(&original) {
                continue;
            }
            let others: Vec<EntityId> = c
                .entities()
                .into_iter()
                .filter(|e| *e != original)
                .collect();
            let point = others.iter().find_map(|e| match self.entity_by_id(*e) {
                Some(SketchEntity::Point(p)) => Some(p.point),
                _ => None,
            });
            let target = match (c, point) {
                (GeometricConstraint::Coincident { .. }, Some(p)) => pieces
                    .iter()
                    .copied()
                    .min_by(|a, b| {
                        let d = |id: EntityId| match self.entity_by_id(id) {
                            Some(SketchEntity::Curve(k)) => nearest_on_carrier(&k.curve, p)
                                .map_or(f64::INFINITY, |q| q.distance_to(p)),
                            _ => f64::INFINITY,
                        };
                        d(*a).total_cmp(&d(*b))
                    })
                    .unwrap_or(pieces[0]),
                _ => {
                    let shared: Vec<EntityId> =
                        others.iter().flat_map(|e| refs_of(self, *e)).collect();
                    pieces
                        .iter()
                        .copied()
                        .find(|piece| refs_of(self, *piece).iter().any(|r| shared.contains(r)))
                        .unwrap_or(pieces[0])
                }
            };
            moved.push(c.map_entities(|e| if e == original { target } else { e }));
        }
        self.constraints.extend(moved);
    }

    /// The relations a split line hands to its new piece `new_id`. Copied, each solved at
    /// once and dropped when it cannot hold: horizontal, vertical, parallel, perpendicular,
    /// collinear, tangent, smooth and polygon constraints, a symmetry about the line, a
    /// point-on-line coincidence (other than the junction's), the offset relations and the
    /// dimensions between the line and another entity (offset, angle, tangent distance,
    /// linear diameter). Moved: the pattern records. A midpoint on the line becomes a
    /// point-on-line coincidence on the original, and a midpoint on the new piece is tried.
    /// The new piece is fixed when the line is.
    fn carry_line_relations(
        &mut self,
        curve_id: EntityId,
        new_id: EntityId,
        junction_id: EntityId,
        is_fixed: bool,
    ) {
        use crate::dimensions::DimensionKind;
        if is_fixed
            && let Some(index) = self.entity_index(new_id)
            && let SketchEntity::Curve(c) = &mut self.entities[index]
        {
            c.is_fixed = true;
        }
        let swap = |e: EntityId| if e == curve_id { new_id } else { e };
        let mut copies: Vec<GeometricConstraint> = Vec::new();
        let mut midpoints: Vec<EntityId> = Vec::new();
        for c in &mut self.constraints {
            if !c.entities().contains(&curve_id) {
                continue;
            }
            match c {
                GeometricConstraint::Horizontal { .. }
                | GeometricConstraint::Vertical { .. }
                | GeometricConstraint::Parallel { .. }
                | GeometricConstraint::Perpendicular { .. }
                | GeometricConstraint::Collinear { .. }
                | GeometricConstraint::Tangent { .. }
                | GeometricConstraint::Smooth { .. }
                | GeometricConstraint::Polygon { .. } => copies.push(c.map_entities(swap)),
                GeometricConstraint::Symmetry { line, .. } if *line == curve_id => {
                    copies.push(c.map_entities(swap));
                }
                GeometricConstraint::Coincident { first, second }
                    if *second == curve_id && *first != junction_id =>
                {
                    copies.push(c.map_entities(swap));
                }
                GeometricConstraint::MidPoint { line, point } if *line == curve_id => {
                    midpoints.push(*point);
                    *c = GeometricConstraint::Coincident {
                        first: *point,
                        second: curve_id,
                    };
                }
                _ => {}
            }
        }
        for c in copies {
            let _ = self.add_solved_constraint(c);
        }
        for point in midpoints {
            let _ = self.add_solved_constraint(GeometricConstraint::MidPoint {
                line: new_id,
                point,
            });
        }
        let dims: Vec<(DimensionKind, f64, Point3, bool)> = self
            .dimensions
            .iter()
            .filter_map(|d| {
                let swapped = match d.kind {
                    DimensionKind::Offset { line, entity_two }
                        if line == curve_id || entity_two == curve_id =>
                    {
                        DimensionKind::Offset {
                            line: swap(line),
                            entity_two: swap(entity_two),
                        }
                    }
                    DimensionKind::Angular {
                        line_one,
                        line_two,
                        supplementary,
                    } if line_one == curve_id || line_two == curve_id => DimensionKind::Angular {
                        line_one: swap(line_one),
                        line_two: swap(line_two),
                        supplementary,
                    },
                    DimensionKind::TangentDistance {
                        entity_one,
                        entity_two,
                    } if entity_one == curve_id => DimensionKind::TangentDistance {
                        entity_one: new_id,
                        entity_two,
                    },
                    DimensionKind::LinearDiameter { line, entity_two }
                        if line == curve_id || entity_two == curve_id =>
                    {
                        DimensionKind::LinearDiameter {
                            line: swap(line),
                            entity_two: swap(entity_two),
                        }
                    }
                    _ => return None,
                };
                Some((swapped, d.value, d.text_position, d.is_driving))
            })
            .collect();
        for (kind, value, text, driving) in dims {
            let plan = crate::edit_plan::EditPlan::default();
            let Some(measured) = self.measure_dimension(&plan, &kind, text) else {
                continue;
            };
            let holds = (measured - value).abs() <= 1e-9 * value.abs().max(1.0);
            let initial = if driving { value } else { measured };
            let Ok(dim) = self.commit_dimension(kind.clone(), initial, text, driving) else {
                continue;
            };
            if driving && !holds && self.drive_dimension(dim.id(), &kind, value).is_err() {
                self.dimensions.retain(|d| d.id() != dim.id());
            }
        }
        let offsets: Vec<crate::offsets::OffsetConstraint> = self
            .offsets
            .iter()
            .filter(|o| o.relates(curve_id))
            .map(|o| o.copied_onto(curve_id, new_id))
            .collect();
        self.offsets.extend(offsets);
        for pattern in &mut self.patterns {
            pattern.hand_over(curve_id, new_id);
        }
    }

    /// The boundaries every other curve of the sketch makes on `shape`.
    fn trim_boundaries(&self, curve_id: EntityId, shape: &Shape) -> Vec<(f64, EntityId)> {
        let mut boundaries = Vec::new();
        for other in self.iter() {
            let SketchEntity::Curve(c) = other else {
                continue;
            };
            if c.id == curve_id {
                continue;
            }
            if let Some(cutter) = Shape::of(&c.curve) {
                boundaries.extend(crossings(shape, &cutter).into_iter().map(|t| (t, c.id)));
            }
        }
        boundaries
    }

    /// `SketchCurve::trim(segmentPoint, createConstraints)` — spec §7.2; see the `trim`
    /// module for the cases and constraints. A non-finite pick and an unknown or non-curve
    /// target fail with code 3 before any edit, as does a pick on an intersection (no
    /// segment to remove there).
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
        let index = self
            .entity_index(curve_id)
            .ok_or(SketchError::InvalidArgument("curve"))?;
        let Some(shape) = Shape::of(&original.curve) else {
            // No parametric form (a degenerate spline): nothing bounds it.
            self.remove_entity_at(index);
            return Ok(vec![]);
        };
        let boundaries = self.trim_boundaries(curve_id, &shape);
        let zero_length = matches!(&original.curve, CurveGeometry::Line(l) if l.direction().dot(l.direction()) <= 0.0);
        if boundaries.is_empty() || zero_length {
            // No intersections: the curve is deleted and the result is empty.
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        // A pick on an intersection names no segment.
        if boundaries
            .iter()
            .any(|(t, _)| shape.point(*t).distance_to(segment_point) <= CUT_TOL)
        {
            return Err(SketchError::InvalidGeometry("trim_not_available"));
        }
        let tol = Tolerance::GLOBAL.equal_point;
        let (lo, hi) = shape.domain();
        let pick = shape.param_of(segment_point);
        let kind = original.kind;
        let at = |t: f64, cutter: EntityId| Boundary {
            position: shape.point(t),
            cutter: Some(cutter),
        };
        if shape.closed() {
            // A closed curve: the cyclic interval containing the pick is removed; the kept
            // piece runs from the interval's end boundary round to its start boundary.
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
                // A single cut or a tangent touch: the whole curve is deleted.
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
            let geometry = cut_piece(&original.curve, &shape, a1, end)?;
            let pieces = vec![Piece {
                geometry,
                cut_ends: vec![at(a1, c1), at(a0, c0)],
                keep_centre: true,
            }];
            return Ok(self.commit_pieces(
                &original,
                piece_kind(kind),
                pieces,
                false,
                create_constraints,
            ));
        }
        // Open curves: the boundaries on the domain, sorted and deduplicated.
        let mut sorted: Vec<(f64, EntityId)> = boundaries
            .into_iter()
            .filter(|(t, _)| *t >= lo - tol && *t <= hi + tol)
            .map(|(t, c)| (t.clamp(lo, hi), c))
            .collect();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
        let bounds: Vec<(f64, EntityId)> = dedupe_boundaries(sorted)
            .into_iter()
            .filter(|(t, _)| *t - lo > tol && hi - *t > tol)
            .collect();
        if bounds.is_empty() {
            // Only the curve's own ends are touched: the whole curve is deleted.
            self.remove_entity_at(index);
            return Ok(vec![]);
        }
        let first = bounds[0];
        let last = *bounds.last().expect("non-empty");
        if pick < first.0 || pick > last.0 {
            // An end cut: the remaining stretch is kept.
            let (geometry, b) = if pick < first.0 {
                (cut_piece(&original.curve, &shape, first.0, hi)?, first)
            } else {
                (cut_piece(&original.curve, &shape, lo, last.0)?, last)
            };
            let pieces = vec![Piece {
                geometry,
                cut_ends: vec![at(b.0, b.1)],
                keep_centre: true,
            }];
            if modified_in_place(kind) {
                self.commit_pieces(&original, kind, pieces, true, create_constraints);
                return Ok(vec![curve_id]);
            }
            return Ok(self.commit_pieces(&original, kind, pieces, false, create_constraints));
        }
        // A middle cut: the pieces below and above the removed stretch replace the curve.
        let below = *bounds
            .iter()
            .rev()
            .find(|(t, _)| *t < pick)
            .unwrap_or(&first);
        let above = *bounds.iter().find(|(t, _)| *t > pick).unwrap_or(&last);
        let pieces = vec![
            Piece {
                geometry: cut_piece(&original.curve, &shape, lo, below.0)?,
                cut_ends: vec![at(below.0, below.1)],
                keep_centre: true,
            },
            Piece {
                geometry: cut_piece(&original.curve, &shape, above.0, hi)?,
                cut_ends: vec![at(above.0, above.1)],
                keep_centre: false,
            },
        ];
        let out = self.commit_pieces(&original, kind, pieces, false, create_constraints);
        if create_constraints && let [l, r] = out.as_slice() {
            match kind {
                CurveKind::Line => self.constraints.push(GeometricConstraint::Collinear {
                    first: *l,
                    second: *r,
                }),
                CurveKind::Arc => self.constraints.push(GeometricConstraint::Concentric {
                    first: *l,
                    second: *r,
                }),
                _ => {}
            }
        }
        Ok(out)
    }

    /// `SketchCurve::split(splitPoint, createConstraints)` — spec §7.2.
    ///
    /// A closed curve (circle, ellipse, closed spline, full-turn arc) is not split: the
    /// result is empty. A split point more than 1e-6 from the curve, on one of its ends, at
    /// the origin (which the request reads as unset) or — for a fitted spline — on one of
    /// its fit points splits nothing: the result is the original alone.
    ///
    /// Otherwise the curve is cut at the split point. The junction is an existing ordinary
    /// SketchPoint at the split position (any coincident constraint between it and the curve
    /// is removed — for a line every relation between them except an offset dimension) or a
    /// new one; both pieces share it. Lines, arcs and elliptical arcs keep their id for one
    /// piece and gain a new curve for the piece between the split point and the nearer end
    /// (split→end on a tie); the result is `[original, new]`. The new piece copies the
    /// original's construction (and a line's centerline) flag; a new arc or elliptical arc
    /// gets its own centre point at the same place and, with `createConstraints`, a
    /// concentric constraint to the original. A split line hands its relations to the new
    /// piece (`carry_line_relations`). A conic is rebuilt in place from its kept end (the
    /// end moves on a tie), the same apex and rho, ending at the junction; its old end point
    /// goes when no other curve uses it and the result is `[conic]`. Splines are
    /// replaced by two new splines (fitted splines through the fit points on each side plus
    /// the split point, other splines by cutting the NURBS); the original is deleted and the
    /// result is `[original id (no longer in the sketch), first piece, second piece]`.
    pub fn split(
        &mut self,
        curve_id: EntityId,
        split_point: Point3,
        create_constraints: bool,
    ) -> Result<Vec<EntityId>, SketchError> {
        let Some(SketchEntity::Curve(original)) = self.entity_by_id(curve_id).cloned() else {
            return Err(SketchError::InvalidArgument("curve"));
        };
        // A non-finite pick is rejected before any edit.
        if !all_finite(split_point) {
            return Err(SketchError::InvalidArgument("splitPoint"));
        }
        let Some(shape) = Shape::of(&original.curve) else {
            return Ok(vec![curve_id]);
        };
        let full_turn = matches!(&original.curve, CurveGeometry::Arc(a) if a.sweep() >= TAU - CUT_TOL)
            || matches!(&original.curve, CurveGeometry::EllipticalArc(e) if e.sweep() >= TAU - CUT_TOL);
        if shape.closed() || full_turn {
            return Ok(vec![]);
        }
        if split_point == Point3::ORIGIN {
            return Ok(vec![curve_id]);
        }
        let (lo, hi) = shape.domain();
        let t = shape.param_of(split_point).clamp(lo, hi);
        let on = shape.point(t);
        let (start, end) = (shape.point(lo), shape.point(hi));
        if on.distance_to(split_point) > CUT_TOL
            || on.distance_to(start) <= CUT_TOL
            || on.distance_to(end) <= CUT_TOL
        {
            return Ok(vec![curve_id]);
        }
        if let CurveGeometry::FittedSpline { fit_points, .. } = &original.curve
            && fit_points.iter().any(|p| p.distance_to(on) <= CUT_TOL)
        {
            return Ok(vec![curve_id]);
        }
        let kind = original.kind;
        let head = cut_piece(&original.curve, &shape, lo, t)?;
        let tail = cut_piece(&original.curve, &shape, t, hi)?;
        // The junction: reused (its relations with the curve removed) or new.
        let (junction_id, _) = self.boundary_point(on);
        if kind == CurveKind::Line {
            // A reused junction loses every constraint and dimension it shares with the line
            // except an offset dimension; the line's equal constraints go.
            self.constraints.retain(|c| {
                let e = c.entities();
                !(e.contains(&junction_id) && e.contains(&curve_id))
                    && !matches!(c, GeometricConstraint::Equal { first, second }
                        if *first == curve_id || *second == curve_id)
            });
            self.dimensions.retain(|d| {
                matches!(d.kind, crate::dimensions::DimensionKind::Offset { .. })
                    || !(d.kind.references(junction_id) && d.kind.references(curve_id))
            });
        } else {
            self.constraints.retain(|c| {
                !matches!(c, GeometricConstraint::Coincident { first, second }
                    if (*first == junction_id && *second == curve_id)
                        || (*first == curve_id && *second == junction_id))
            });
        }
        let ends = [(on, junction_id)];
        if let CurveGeometry::Conic {
            rho,
            control_points,
            ..
        } = &original.curve
        {
            // A conic is rebuilt in place from its kept end, the same apex and rho, to the
            // junction; the cut-off part is dropped and no curve is added.
            let (start, apex, end) = (control_points[0], control_points[1], control_points[2]);
            let end_moves = on.distance_to(end) <= on.distance_to(start);
            let (from, to) = if end_moves { (start, on) } else { (on, end) };
            let nurbs = Some(conic_nurbs(from, apex, to, *rho).ok_or_else(failed)?);
            let geometry = CurveGeometry::Conic {
                nurbs,
                rho: *rho,
                control_points: vec![from, apex, to],
            };
            let moved_end = if end_moves { end } else { start };
            let old_point = original.point_refs.iter().copied().find(|r| {
                matches!(self.entity_by_id(*r),
                    Some(SketchEntity::Point(p)) if p.point.distance_to(moved_end) <= CUT_TOL)
            });
            if let Some(index) = self.entity_index(curve_id)
                && let SketchEntity::Curve(c) = &mut self.entities[index]
            {
                c.curve = geometry;
                match old_point {
                    Some(old) => {
                        for r in &mut c.point_refs {
                            if *r == old {
                                *r = junction_id;
                            }
                        }
                    }
                    None => c.point_refs.push(junction_id),
                }
            }
            if let Some(old) = old_point {
                let used = self
                    .iter()
                    .any(|e| matches!(e, SketchEntity::Curve(c) if c.point_refs.contains(&old)));
                if !used {
                    self.delete_entity(old);
                }
            }
            return Ok(vec![curve_id]);
        }
        if is_spline(kind) {
            let first = {
                let refs = self.piece_refs(&original, &head, &ends, true);
                self.push_piece(&original, kind, head, refs)
            };
            let second = {
                let refs = self.piece_refs(&original, &tail, &ends, true);
                self.push_piece(&original, kind, tail, refs)
            };
            self.reattach_constraints(curve_id, &[first, second]);
            if let Some(index) = self.entity_index(curve_id) {
                self.remove_entity_at(index);
            }
            return Ok(vec![curve_id, first, second]);
        }
        // The new piece runs from the split point to the nearer end (split→end on a tie).
        let (kept, new) = if on.distance_to(end) <= on.distance_to(start) {
            (head, tail)
        } else {
            (tail, head)
        };
        let new_refs = self.piece_refs(&original, &new, &ends, false);
        let kept_refs = self.piece_refs(&original, &kept, &ends, true);
        if let Some(index) = self.entity_index(curve_id)
            && let SketchEntity::Curve(c) = &mut self.entities[index]
        {
            c.curve = kept;
            c.point_refs = kept_refs;
        }
        let new_id = self.push_piece(&original, kind, new, new_refs);
        if kind == CurveKind::Line {
            self.carry_line_relations(curve_id, new_id, junction_id, original.is_fixed);
        }
        if create_constraints && matches!(kind, CurveKind::Arc | CurveKind::EllipticalArc) {
            self.constraints.push(GeometricConstraint::Concentric {
                first: curve_id,
                second: new_id,
            });
        }
        Ok(vec![curve_id, new_id])
    }
}
