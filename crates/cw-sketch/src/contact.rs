//! Solving for the constraints that bring curves together or mirror them: tangent, smooth
//! (curvature) and symmetry, and the horizontal and vertical alignment of two points. As
//! with the other constraints the first entity stays and the second one moves; a spline
//! takes the change at its end whichever place it has, since the other curve cannot.
//!
//! A tangency at an end the two curves share is kept there: a line turns about the shared
//! point, an arc keeps its two ends and changes its centre, a control-point spline moves
//! the control point next to the end, a fitted spline takes a condition at its end fit
//! point. Curves that share no end are moved straight across until they touch: a line and
//! a circle or ellipse, or two of those, which touch from outside or inside, whichever is
//! nearer.

use cw_geom::Arc3D;
use cw_math::{CurveEvaluator, Matrix4, Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::dimensions::point_line_distance;
use crate::edit_plan::EditPlan;
use crate::entity::{CurveGeometry, CurveKind, EntityId, FitCondition, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, reflect_curve, scale_about_point, transform_curve};
use crate::solve::{centre_of, features, radius_of};

/// The tolerance a solved tangency or symmetry must meet (cm; the sine of an angle).
const CONTACT_TOL: f64 = 1e-7;
/// The distance within which two curve ends are one point.
const JOINT_TOL: f64 = 1e-6;

fn unsupported() -> SketchError {
    SketchError::InvalidGeometry("contact_unsupported")
}

fn conflict() -> SketchError {
    SketchError::InvalidGeometry("constraint_conflict")
}

/// A constraint of this module's kinds the geometry meets, and whether its two curves meet
/// in an end they share.
#[derive(Clone, Debug)]
pub(crate) struct Contact {
    constraint: GeometricConstraint,
    /// The place of the shared end in each curve's pair of ends.
    joined: Option<[usize; 2]>,
}

/// How a curve leaves one of its ends: the end, the unit direction into the curve and the
/// curvature vector.
#[derive(Clone, Copy, Debug)]
pub(crate) struct End {
    pub(crate) at: Point3,
    pub(crate) into: Vector3,
    pub(crate) curvature: Vector3,
}

/// The two ends of an open curve.
pub(crate) fn ends(g: &CurveGeometry) -> Option<[End; 2]> {
    if let CurveGeometry::Line(l) = g {
        let d = l.direction();
        if d.length() <= JOINT_TOL {
            return None;
        }
        let d = d.normalized();
        let still = Vector3::new(0.0, 0.0, 0.0);
        return Some([
            End {
                at: l.start(),
                into: d,
                curvature: still,
            },
            End {
                at: l.end(),
                into: -d,
                curvature: still,
            },
        ]);
    }
    if matches!(g, CurveGeometry::Circle(_) | CurveGeometry::Ellipse(_)) {
        return None;
    }
    let curve = g.to_curve3d()?;
    let (a, b) = curve.parameter_extents()?;
    let end = |t: f64, sense: f64| {
        let e = curve.evaluate(t, 2).ok()?;
        let (d1, d2) = (e.d1, e.d2);
        let speed = d1.length();
        if speed.is_nan() || speed <= f64::MIN_POSITIVE {
            return None;
        }
        let unit = d1 * (1.0 / speed);
        Some(End {
            at: e.point,
            into: unit * sense,
            curvature: (d2 - unit * d2.dot(unit)) * (1.0 / (speed * speed)),
        })
    };
    let pair = [end(a, 1.0)?, end(b, -1.0)?];
    (pair[0].at.distance_to(pair[1].at) > JOINT_TOL).then_some(pair)
}

/// The ends two curves share: the place in each curve's pair of ends.
pub(crate) fn joint(a: &CurveGeometry, b: &CurveGeometry) -> Option<(End, End, usize)> {
    let (ea, eb) = (ends(a)?, ends(b)?);
    for p in ea {
        for (j, q) in eb.iter().enumerate() {
            if p.at.distance_to(q.at) <= JOINT_TOL {
                return Some((p, *q, j));
            }
        }
    }
    None
}

fn sine(a: Vector3, b: Vector3) -> f64 {
    a.cross(b).length()
}

fn is_spline(g: &CurveGeometry) -> bool {
    matches!(
        g,
        CurveGeometry::ControlPointSpline { .. }
            | CurveGeometry::FittedSpline { .. }
            | CurveGeometry::FixedSpline { .. }
    )
}

/// A circle or ellipse, whole or an arc of it: its centre and half axes as vectors.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Round {
    pub(crate) centre: Point3,
    axes: [Vector3; 2],
}

impl Round {
    pub(crate) fn of(g: &CurveGeometry) -> Option<Self> {
        let of = |centre, major: Vector3, normal: Vector3, a: f64, b: f64| {
            let u = major.normalized();
            Self {
                centre,
                axes: [u * a, normal.cross(u).normalized() * b],
            }
        };
        Some(match g {
            CurveGeometry::Ellipse(e) => of(
                e.center(),
                e.major_axis(),
                e.normal(),
                e.major_radius(),
                e.minor_radius(),
            ),
            CurveGeometry::EllipticalArc(e) => of(
                e.center(),
                e.major_axis(),
                e.normal(),
                e.major_radius(),
                e.minor_radius(),
            ),
            CurveGeometry::Circle(c) => of(
                c.center(),
                c.reference_vector(),
                c.normal(),
                c.radius(),
                c.radius(),
            ),
            CurveGeometry::Arc(a) => of(
                a.center(),
                a.reference_vector(),
                a.normal(),
                a.radius(),
                a.radius(),
            ),
            _ => return None,
        })
    }

    /// From the centre to the point of the curve whose outward normal is the unit `n`.
    fn reach(&self, n: Vector3) -> Vector3 {
        let [a, b] = self.axes;
        let (x, y) = (a.dot(n), b.dot(n));
        (a * x + b * y) * (1.0 / x.hypot(y))
    }

    /// The unit normal of its plane.
    pub(crate) fn normal(&self) -> Vector3 {
        self.axes[0].cross(self.axes[1]).normalized()
    }

    /// Whether the line through `at` along the unit `d` lies in its plane.
    fn holds_line(&self, at: Point3, d: Vector3) -> bool {
        let n = self.normal();
        (at - self.centre).dot(n).abs() <= CONTACT_TOL && d.dot(n).abs() <= CONTACT_TOL
    }

    /// The distance from the centre to the tangent line with the unit normal `n`.
    pub(crate) fn extent(&self, n: Vector3) -> f64 {
        self.axes[0].dot(n).hypot(self.axes[1].dot(n))
    }
}

/// The shortest move of `b` that makes it touch `a`, from outside or inside.
pub(crate) fn touching_shift(a: &Round, b: &Round) -> Vector3 {
    // The points with one normal (from inside) or opposite normals (from outside) meet.
    let shift = |t: f64, side: f64| {
        let n = Vector3::new(t.cos(), t.sin(), 0.0);
        (a.centre + a.reach(n)) - (b.centre + b.reach(n) * side)
    };
    const STEPS: u32 = 360;
    let step = std::f64::consts::TAU / f64::from(STEPS);
    let mut best: Option<Vector3> = None;
    for side in [1.0, -1.0] {
        let length = |t: f64| shift(t, side).length();
        for i in 0..STEPS {
            let t = f64::from(i) * step;
            if length(t) > length(t - step) || length(t) > length(t + step) {
                continue;
            }
            // Golden section about each least sample.
            let ratio = (5_f64.sqrt() - 1.0) / 2.0;
            let (mut low, mut high) = (t - step, t + step);
            for _ in 0..80 {
                let (p, q) = (high - (high - low) * ratio, low + (high - low) * ratio);
                if length(p) <= length(q) {
                    high = q;
                } else {
                    low = p;
                }
            }
            let found = shift((low + high) / 2.0, side);
            if best.is_none_or(|b| found.length() < b.length()) {
                best = Some(found);
            }
        }
    }
    best.unwrap_or(Vector3::ZERO)
}

/// Whether two curves touch along one direction; `None` for a pair that shares no end and
/// is not made of lines, circles and ellipses.
fn tangent(a: &CurveGeometry, b: &CurveGeometry) -> Option<bool> {
    if let Some((p, q, _)) = joint(a, b) {
        return Some(sine(p.into, q.into) <= CONTACT_TOL);
    }
    let gap = match (a, b) {
        (CurveGeometry::Line(l), g) | (g, CurveGeometry::Line(l)) => {
            let round = Round::of(g)?;
            let d = l.direction().normalized();
            if !round.holds_line(l.start(), d) {
                return Some(false);
            }
            let normal = round.normal().cross(d);
            (point_line_distance(round.centre, l) - round.extent(normal)).abs()
        }
        (g, h) if radius_of(g).is_none() || radius_of(h).is_none() => {
            touching_shift(&Round::of(g)?, &Round::of(h)?).length()
        }
        (g, h) => {
            let (ra, rb) = (radius_of(g)?, radius_of(h)?);
            let (one, two) = (Round::of(g)?, Round::of(h)?);
            if sine(one.normal(), two.normal()) > CONTACT_TOL
                || (two.centre - one.centre).dot(one.normal()).abs() > CONTACT_TOL
            {
                return Some(false);
            }
            let d = one.centre.distance_to(two.centre);
            // One circle on the other touches nowhere in particular.
            if d <= JOINT_TOL {
                return Some(false);
            }
            (d - (ra + rb)).abs().min((d - (ra - rb).abs()).abs())
        }
    };
    Some(gap <= CONTACT_TOL)
}

/// The first two interior knot distances of a clamped spline from one end.
fn knot_steps(degree: usize, knots: &[f64], from_end: bool) -> Option<(f64, f64)> {
    let n = knots.len();
    let at = |i: usize| -> Option<f64> {
        if from_end {
            Some(knots[n - 1] - *knots.get(n.checked_sub(1 + i)?)?)
        } else {
            Some(*knots.get(i)? - knots[0])
        }
    };
    let (one, two) = (at(degree + 1)?, at(degree + 2)?);
    (one > 0.0 && two > 0.0).then_some((one, two))
}

/// A fitted spline whose end `end` leaves along `into`, with the curvature vector
/// `curvature` when one is given: its end fit point takes the condition.
fn bent_fit(
    g: &CurveGeometry,
    end: usize,
    into: Vector3,
    curvature: Option<Vector3>,
) -> Option<CurveGeometry> {
    let CurveGeometry::FittedSpline {
        degree,
        fit_points,
        conditions,
        ..
    } = g
    else {
        return None;
    };
    let index = if end == 0 { 0 } else { fit_points.len() - 1 };
    let curve = crate::spline_fit::fitted_spline_curve(g)?;
    let length = crate::spline_fit::handle_tangent(fit_points, &curve, index)?.length();
    if !length.is_finite() || length <= JOINT_TOL {
        return None;
    }
    let mut conditions = conditions.clone();
    conditions.retain(|c| c.index != index);
    conditions.push(FitCondition {
        index,
        tangent: into * if end == 0 { length } else { -length },
        curvature,
    });
    conditions.sort_by_key(|c| c.index);
    let bent = CurveGeometry::FittedSpline {
        degree: *degree,
        fit_points: fit_points.clone(),
        conditions,
        curve: None,
    };
    crate::spline_fit::fitted_spline_curve(&bent).map(|_| bent)
}

/// A control-point spline whose end `end` leaves along `into`, and with the curvature
/// vector `curvature` when one is given.
fn bent_spline(
    g: &CurveGeometry,
    end: usize,
    into: Vector3,
    curvature: Option<Vector3>,
) -> Option<CurveGeometry> {
    let CurveGeometry::ControlPointSpline {
        degree,
        control_points,
        knots,
    } = g
    else {
        return bent_fit(g, end, into, curvature);
    };
    let n = control_points.len();
    let index = |i: usize| if end == 0 { i } else { n - 1 - i };
    let mut points = control_points.clone();
    let origin = points[index(0)];
    let handle = *points.get(index(1))? - origin;
    let length = handle.length();
    if length <= JOINT_TOL {
        return None;
    }
    points[index(1)] = origin + into * length;
    if let Some(k) = curvature {
        let p = *degree as usize;
        if p < 2 || n < 3 {
            return None;
        }
        let (one, two) = if knots.len() > p + 2 {
            knot_steps(p, knots, end == 1)?
        } else {
            (1.0, 1.0)
        };
        #[allow(clippy::cast_precision_loss)]
        let p = p as f64;
        // The curvature at a clamped end is the part of the third control point across the
        // tangent, scaled by the knot steps and the first leg.
        let across = k * (length * length * p * two / ((p - 1.0) * one));
        let reach = points[index(2)] - origin;
        points[index(2)] = origin + into * reach.dot(into) + across;
    }
    Some(CurveGeometry::ControlPointSpline {
        degree: *degree,
        control_points: points,
        knots: knots.clone(),
    })
}

/// The arc through the same two ends that leaves the end `at` along `into`.
fn bent_arc(arc: &Arc3D, at: Point3, into: Vector3) -> Option<CurveGeometry> {
    let (start, end) = (arc.start_point(), arc.end_point());
    let from_start = start.distance_to(at) <= end.distance_to(at);
    let other = if from_start { end } else { start };
    let chord = other - at;
    let across = Vector3::Z.cross(into).normalized();
    let height = chord.dot(across);
    if height.abs() <= JOINT_TOL {
        return None;
    }
    let r = chord.dot(chord) / (2.0 * height);
    let centre = at + across * r;
    // The sketch's arcs turn counterclockwise; one that leaves `at` with its centre on the
    // left starts there.
    let (first, last) = if r > 0.0 { (at, other) } else { (other, at) };
    let x = (first - centre).normalized();
    let y = Vector3::Z.cross(x);
    let v = last - centre;
    let sweep = v.dot(y).atan2(v.dot(x)).rem_euclid(std::f64::consts::TAU);
    Arc3D::create_proper(centre, Vector3::Z, x, r.abs(), 0.0, sweep)
        .ok()
        .map(CurveGeometry::Arc)
}

impl Sketch {
    fn contact_curve(&self, plan: &EditPlan, id: EntityId) -> Option<CurveGeometry> {
        match plan.current(self, id)? {
            SketchEntity::Curve(c) => Some(c.curve.clone()),
            _ => None,
        }
    }

    fn contact_point(&self, plan: &EditPlan, id: EntityId) -> Option<Point3> {
        match plan.current(self, id)? {
            SketchEntity::Point(p) => Some(p.point),
            _ => None,
        }
    }

    /// Whether the planned geometry meets a constraint of this module's kinds; `None` when
    /// that cannot be told.
    pub(crate) fn contact_holds(&self, plan: &EditPlan, c: &GeometricConstraint) -> Option<bool> {
        match c {
            GeometricConstraint::Tangent { first, second } => tangent(
                &self.contact_curve(plan, *first)?,
                &self.contact_curve(plan, *second)?,
            ),
            GeometricConstraint::Smooth { first, second } => {
                let (p, q, _) = joint(
                    &self.contact_curve(plan, *first)?,
                    &self.contact_curve(plan, *second)?,
                )?;
                let scale = p.curvature.length().max(1.0);
                Some(
                    p.into.dot(q.into) < 0.0
                        && sine(p.into, q.into) <= CONTACT_TOL
                        && (p.curvature - q.curvature).length() <= CONTACT_TOL * scale,
                )
            }
            GeometricConstraint::HorizontalPoints { first, second } => {
                let (p, q) = (
                    self.contact_point(plan, *first)?,
                    self.contact_point(plan, *second)?,
                );
                Some((p.y - q.y).abs() <= CONTACT_TOL)
            }
            GeometricConstraint::VerticalPoints { first, second } => {
                let (p, q) = (
                    self.contact_point(plan, *first)?,
                    self.contact_point(plan, *second)?,
                );
                Some((p.x - q.x).abs() <= CONTACT_TOL)
            }
            GeometricConstraint::Symmetry {
                first,
                second,
                line,
            } => {
                let axis = self.contact_axis(plan, *line)?;
                if let Some(p) = self.contact_point(plan, *first) {
                    let q = self.contact_point(plan, *second)?;
                    return Some(reflect(p, axis).distance_to(q) <= CONTACT_TOL);
                }
                let image = reflect_curve(&self.contact_curve(plan, *first)?, axis.0, axis.1)?;
                same_curve(&image, &self.contact_curve(plan, *second)?)
            }
            _ => None,
        }
    }

    fn contact_axis(&self, plan: &EditPlan, line: EntityId) -> Option<(Point3, Vector3)> {
        match self.contact_curve(plan, line)? {
            CurveGeometry::Line(l) if l.direction().length() > JOINT_TOL => {
                Some((l.start(), l.direction().normalized()))
            }
            _ => None,
        }
    }

    /// Plans the change that meets a constraint of this module's kinds.
    pub(crate) fn plan_contact(
        &self,
        plan: &mut EditPlan,
        c: &GeometricConstraint,
    ) -> Result<(), SketchError> {
        match c {
            GeometricConstraint::Tangent { first, second } => {
                let a = self.contact_curve(plan, *first).ok_or(conflict())?;
                let b = self.contact_curve(plan, *second).ok_or(conflict())?;
                // A spline changes at its end, whichever curve was picked first.
                if is_spline(&a) && !is_spline(&b) {
                    self.plan_tangent(plan, &b, *first, &a)
                } else {
                    self.plan_tangent(plan, &a, *second, &b)
                }
            }
            GeometricConstraint::Smooth { first, second } => {
                let a = self.contact_curve(plan, *first).ok_or(conflict())?;
                let b = self.contact_curve(plan, *second).ok_or(conflict())?;
                let bends = |g: &CurveGeometry| {
                    matches!(
                        g,
                        CurveGeometry::ControlPointSpline { .. }
                            | CurveGeometry::FittedSpline { .. }
                    )
                };
                let (still, moved, id) = if bends(&b) {
                    (&a, &b, *second)
                } else if bends(&a) {
                    (&b, &a, *first)
                } else {
                    return Err(unsupported());
                };
                let (p, _, end) = joint(still, moved)
                    .ok_or(SketchError::InvalidGeometry("smooth_needs_joint"))?;
                let bent =
                    bent_spline(moved, end, -p.into, Some(p.curvature)).ok_or(unsupported())?;
                self.plan_reshape(plan, id, bent)
            }
            GeometricConstraint::HorizontalPoints { first, second }
            | GeometricConstraint::VerticalPoints { first, second } => {
                let p = self.contact_point(plan, *first).ok_or(conflict())?;
                let q = self.contact_point(plan, *second).ok_or(conflict())?;
                let level = matches!(c, GeometricConstraint::HorizontalPoints { .. });
                let onto = |still: Point3, moved: Point3| {
                    if level {
                        Point3::new(moved.x, still.y, moved.z)
                    } else {
                        Point3::new(still.x, moved.y, moved.z)
                    }
                };
                // A fixed point (the origin) stays: the other one moves.
                let fixed = self
                    .entity_by_id(*second)
                    .is_some_and(SketchEntity::is_fixed);
                if fixed {
                    plan.move_point(self, *first, onto(q, p))
                } else {
                    plan.move_point(self, *second, onto(p, q))
                }
            }
            GeometricConstraint::Symmetry {
                first,
                second,
                line,
            } => {
                let axis = self.contact_axis(plan, *line).ok_or(conflict())?;
                if let Some(p) = self.contact_point(plan, *first) {
                    return plan.move_point(self, *second, reflect(p, axis));
                }
                let a = self.contact_curve(plan, *first).ok_or(conflict())?;
                let b = self.contact_curve(plan, *second).ok_or(conflict())?;
                let mut image = reflect_curve(&a, axis.0, axis.1).ok_or(unsupported())?;
                // A line keeps the ends it has: the mirrored line runs the way it does.
                if let (CurveGeometry::Line(l), CurveGeometry::Line(m)) = (&image, &b)
                    && l.start().distance_to(m.start()) + l.end().distance_to(m.end())
                        > l.start().distance_to(m.end()) + l.end().distance_to(m.start())
                {
                    image = CurveGeometry::Line(SketchLine::new(l.end(), l.start()));
                }
                self.plan_reshape(plan, *second, image)
            }
            _ => Err(conflict()),
        }
    }

    /// Plans the curve `id` (geometry `b`) tangent to `a`, which stays.
    fn plan_tangent(
        &self,
        plan: &mut EditPlan,
        a: &CurveGeometry,
        id: EntityId,
        b: &CurveGeometry,
    ) -> Result<(), SketchError> {
        if let Some((p, q, end)) = joint(a, b) {
            // The curve goes on past the joint, or turns back along the first one when it
            // is nearer to that now.
            let into = if q.into.dot(p.into) > 0.0 && !is_spline(b) {
                p.into
            } else {
                -p.into
            };
            let bent = match b {
                CurveGeometry::Line(l) => {
                    let length = l.direction().length();
                    let far = q.at + into * length;
                    Some(CurveGeometry::Line(if end == 0 {
                        SketchLine::new(q.at, far)
                    } else {
                        SketchLine::new(far, q.at)
                    }))
                }
                CurveGeometry::Arc(arc) => bent_arc(arc, q.at, into),
                other => bent_spline(other, end, into, None),
            };
            return self.plan_reshape(plan, id, bent.ok_or(unsupported())?);
        }
        let shift = match (a, b) {
            (CurveGeometry::Line(l), g) => {
                let round = Round::of(g).ok_or(unsupported())?;
                let side = across(l, round.centre);
                side.0 * (round.extent(side.0) - side.1)
            }
            (g, CurveGeometry::Line(l)) => {
                let round = Round::of(g).ok_or(unsupported())?;
                let side = across(l, round.centre);
                // The line moves the other way than its circle would.
                side.0 * (side.1 - round.extent(side.0))
            }
            (g, h) if radius_of(g).is_none() || radius_of(h).is_none() => touching_shift(
                &Round::of(g).ok_or(unsupported())?,
                &Round::of(h).ok_or(unsupported())?,
            ),
            (g, h) => {
                let (ra, rb) = (
                    radius_of(g).ok_or(unsupported())?,
                    radius_of(h).ok_or(unsupported())?,
                );
                let (ca, cb) = (
                    centre_of(g).ok_or(unsupported())?,
                    centre_of(h).ok_or(unsupported())?,
                );
                let v = cb - ca;
                let d = v.length();
                let u = if d > JOINT_TOL {
                    v * (1.0 / d)
                } else {
                    Vector3::X
                };
                let (outside, inside) = (ra + rb, (ra - rb).abs());
                let wanted = if (d - inside).abs() < (d - outside).abs() {
                    inside
                } else {
                    outside
                };
                u * (wanted - d)
            }
        };
        let moved = transform_curve(b, &Matrix4::from_translation(shift))?;
        self.plan_reshape(plan, id, moved)
    }

    /// Drags the entity `id` with the pointer going from `from` to `to`: a point or line goes
    /// with it, a circle's or arc's rim sets the radius, and what is tied to them follows.
    /// Fixed geometry, dimensions and constraints hold; false when they let nothing move.
    ///
    /// # Errors
    /// Code 3 for an id that names no point or curve of the sketch, or a position that is
    /// not finite.
    pub fn drag(&mut self, id: EntityId, from: Point3, to: Point3) -> Result<bool, SketchError> {
        let entity = self
            .entity_by_id(id)
            .ok_or(SketchError::InvalidArgument("sketchEntity"))?
            .clone();
        let shift = to - from;
        if !shift.length().is_finite() {
            return Err(SketchError::EditInput("degenerate_transform"));
        }
        if entity.is_fixed() || shift.length() <= 0.0 {
            return Ok(false);
        }
        let (held, contacts) = (self.clone(), self.contacts());
        let moved = self.drag_free(id, &entity, from, to)?;
        // Curves that touched or mirrored each other go on doing so, or nothing moves.
        let kept = moved && self.keep_contacts(&contacts, id);
        // Curves pushed back to where they were have not moved.
        let changed = kept
            && self
                .positions()
                .iter()
                .zip(held.positions())
                .any(|(p, q)| p.distance_to(q) > 1e-9);
        if !changed {
            self.restore(held);
        }
        Ok(changed)
    }

    /// The constraints only [`Self::contact_holds`] checks that the geometry meets now.
    pub(crate) fn contacts(&self) -> Vec<Contact> {
        self.constraints
            .iter()
            .filter_map(|c| self.contact(c))
            .collect()
    }

    /// `c` as a contact, when it is one and the geometry meets it.
    pub(crate) fn contact(&self, c: &GeometricConstraint) -> Option<Contact> {
        let plan = EditPlan::default();
        (self.contact_holds(&plan, c) == Some(true)).then(|| {
            let joined = match c {
                GeometricConstraint::Tangent { first, second }
                | GeometricConstraint::Smooth { first, second } => self
                    .contact_curve(&plan, *first)
                    .zip(self.contact_curve(&plan, *second))
                    .and_then(|(a, b)| {
                        let (p, _, j) = joint(&a, &b)?;
                        let i = ends(&a)?
                            .iter()
                            .position(|e| e.at.distance_to(p.at) <= JOINT_TOL)?;
                        Some([i, j])
                    }),
                _ => None,
            };
            Contact {
                constraint: c.clone(),
                joined,
            }
        })
    }

    /// The shift that brings the shared end of a contact's second curve back to the first
    /// one's; `None` when a curve has no ends.
    fn joint_gap(&self, plan: &EditPlan, contact: &Contact) -> Option<Vector3> {
        let Some([i, j]) = contact.joined else {
            return Some(Vector3::ZERO);
        };
        let ids = contact.constraint.entities();
        let a = ends(&self.contact_curve(plan, *ids.first()?)?)?;
        let b = ends(&self.contact_curve(plan, *ids.get(1)?)?)?;
        Some(a[i].at - b[j].at)
    }

    /// Whether the planned geometry still meets a contact, in the end it was met in.
    fn contact_kept(&self, plan: &EditPlan, contact: &Contact) -> bool {
        self.contact_holds(plan, &contact.constraint) == Some(true)
            && self
                .joint_gap(plan, contact)
                .is_some_and(|gap| gap.length() <= JOINT_TOL)
    }

    /// Plans a contact met again by a move of its second curve, or of its first one.
    fn plan_kept(&self, contact: &Contact, move_first: bool) -> Result<EditPlan, SketchError> {
        let mut plan = EditPlan::default();
        let c = &contact.constraint;
        let gap = self.joint_gap(&plan, contact).ok_or(conflict())?;
        if gap.length() > JOINT_TOL {
            let ids = c.entities();
            let (id, by) = if move_first {
                (ids[0], -gap)
            } else {
                (ids[1], gap)
            };
            self.plan_curve_transform(&mut plan, id, &Matrix4::from_translation(by))?;
        }
        if self.contact_holds(&plan, c) != Some(true) {
            let other = move_first.then(|| c.exchanged()).flatten();
            self.plan_contact(&mut plan, other.as_ref().unwrap_or(c))?;
        }
        self.reattach(&mut plan, None)?;
        self.verify_plan_without(&plan, None, None, &[], &[])?;
        if self.contact_kept(&plan, contact) {
            Ok(plan)
        } else {
            Err(conflict())
        }
    }

    /// Meets again the constraints of `contacts` an edit of `held` broke, by moving their
    /// other curves; false, with the sketch as the edit left it, when that is not possible.
    pub(crate) fn keep_contacts(&mut self, contacts: &[Contact], held: EntityId) -> bool {
        let left = self.clone();
        // Meeting one constraint may break another: a few rounds settle a chain of them.
        for _ in 0..=contacts.len() {
            let mut met = true;
            for contact in contacts {
                let now = EditPlan::default();
                if self.contact_kept(&now, contact) {
                    continue;
                }
                met = false;
                // The edited entity stays where the edit put it.
                let moves_held = contact.constraint.entities().get(1) == Some(&held);
                let plans: Vec<EditPlan> = [moves_held, !moves_held]
                    .into_iter()
                    .filter_map(|first| self.plan_kept(contact, first).ok())
                    .collect();
                // A move that leaves the other constraints met comes before one that breaks
                // them for the next round.
                let breaks_none = |plan: &EditPlan| {
                    contacts
                        .iter()
                        .all(|o| !self.contact_kept(&now, o) || self.contact_kept(plan, o))
                };
                let best = plans.iter().position(breaks_none).unwrap_or(0);
                let Some(plan) = plans.into_iter().nth(best) else {
                    self.restore(left);
                    return false;
                };
                self.commit_plan(plan);
            }
            if met {
                return true;
            }
        }
        self.restore(left);
        false
    }

    /// The drag before the curves that touch are looked after.
    fn drag_free(
        &mut self,
        id: EntityId,
        entity: &SketchEntity,
        from: Point3,
        to: Point3,
    ) -> Result<bool, SketchError> {
        let shift = to - from;
        if let SketchEntity::Curve(c) = entity
            && let (Some(centre), Some(r)) = (centre_of(&c.curve), radius_of(&c.curve))
        {
            let wanted = r + to.distance_to(centre) - from.distance_to(centre);
            return Ok(wanted > JOINT_TOL && self.resize_round(id, &c.curve, centre, wanted / r));
        }
        // What is not tied elsewhere stays where it is: only the lines at a dragged point
        // stretch, and a dragged line keeps its direction and length. The solver spreads the
        // change over everything, so it is asked when that is not enough.
        let translated = |s: &mut Self| {
            let before = s.clone();
            let moved = s
                .move_entities(
                    &[crate::sketch::SketchEntityArg::Entity(id)],
                    &Matrix4::from_translation(shift),
                )
                .is_ok()
                && s.positions() != before.positions();
            if !moved {
                *s = before;
            }
            moved
        };
        if translated(self) {
            return Ok(true);
        }
        let held = self.clone();
        match self.drag_by_solver(id, shift) {
            Some(Ok(moved)) => Ok(moved),
            Some(Err(_)) => {
                self.restore(held);
                Ok(false)
            }
            None => Ok(false),
        }
    }

    /// The points, the curves' defining points and a point of each circle and arc, to tell
    /// whether an edit moved any.
    pub(crate) fn positions(&self) -> Vec<Point3> {
        self.iter()
            .flat_map(|e| match e {
                SketchEntity::Point(p) => vec![p.point],
                SketchEntity::Curve(c) => {
                    let mut points = features(&c.curve);
                    if let (Some(at), Some(r)) = (centre_of(&c.curve), radius_of(&c.curve)) {
                        points.push(at + Vector3::X * r);
                    }
                    points
                }
                SketchEntity::Text(_) => Vec::new(),
            })
            .collect()
    }

    /// Scales a circle or arc about its centre when its dimensions and constraints allow.
    fn resize_round(
        &mut self,
        id: EntityId,
        curve: &CurveGeometry,
        centre: Point3,
        factor: f64,
    ) -> bool {
        let mut plan = EditPlan::default();
        let planned = transform_curve(curve, &scale_about_point(centre, factor))
            .and_then(|g| self.plan_reshape(&mut plan, id, g))
            .and_then(|()| self.reattach(&mut plan, None))
            .and_then(|()| self.verify_plan_without(&plan, None, None, &[], &[]));
        if planned.is_ok() {
            self.commit_plan(plan);
        }
        planned.is_ok()
    }

    /// Keeps the points tied by a symmetry, a midpoint or an alignment with what the plan
    /// moves: the free point of each pair follows. True when a point moved.
    pub(crate) fn follow_pairs(&self, plan: &mut EditPlan) -> Result<bool, SketchError> {
        let mut changed = false;
        for c in &self.constraints {
            let (id, to) = match c {
                GeometricConstraint::Symmetry {
                    first,
                    second,
                    line,
                } => {
                    let (Some(p), Some(q)) = (
                        self.contact_point(plan, *first),
                        self.contact_point(plan, *second),
                    ) else {
                        continue;
                    };
                    let Some(axis) = self.contact_axis(plan, *line) else {
                        continue;
                    };
                    match (plan.moves_point(*first), plan.moves_point(*second)) {
                        (true, true) => continue,
                        (false, true) => (*first, reflect(q, axis)),
                        _ => (*second, reflect(p, axis)),
                    }
                }
                GeometricConstraint::MidPoint { line, point } => {
                    if plan.planned(*line).is_none() || plan.moves_point(*point) {
                        continue;
                    }
                    let Some(g) = self.contact_curve(plan, *line) else {
                        continue;
                    };
                    let Some(middle) = middle_of(&g) else {
                        continue;
                    };
                    (*point, middle)
                }
                GeometricConstraint::HorizontalPoints { first, second }
                | GeometricConstraint::VerticalPoints { first, second } => {
                    let (Some(p), Some(q)) = (
                        self.contact_point(plan, *first),
                        self.contact_point(plan, *second),
                    ) else {
                        continue;
                    };
                    let level = matches!(c, GeometricConstraint::HorizontalPoints { .. });
                    let onto = |still: Point3, moved: Point3| {
                        if level {
                            Point3::new(moved.x, still.y, moved.z)
                        } else {
                            Point3::new(still.x, moved.y, moved.z)
                        }
                    };
                    match (plan.moves_point(*first), plan.moves_point(*second)) {
                        (true, false) => (*second, onto(p, q)),
                        (false, true) => (*first, onto(q, p)),
                        _ => continue,
                    }
                }
                _ => continue,
            };
            let there = self
                .contact_point(plan, id)
                .is_some_and(|now| now.distance_to(to) <= 1e-9);
            // Only what the plan touches is followed; what was off before stays.
            let touched = c.entities().iter().any(|e| plan.planned(*e).is_some());
            if there || !touched {
                continue;
            }
            plan.move_point(self, id, to)?;
            changed = true;
        }
        Ok(changed)
    }
}

/// The direction from a line to a point off it, and the distance.
fn across(l: &SketchLine, p: Point3) -> (Vector3, f64) {
    let d = l.direction().normalized();
    let v = p - l.start();
    let n = v - d * v.dot(d);
    let gap = n.length();
    if gap > 1e-9 {
        (n * (1.0 / gap), gap)
    } else {
        (Vector3::Z.cross(d).normalized(), 0.0)
    }
}

pub(crate) fn reflect(p: Point3, (at, dir): (Point3, Vector3)) -> Point3 {
    // Across the upright plane through the line, as mirrored curves are: the height stays.
    let n = dir
        .cross(Vector3::Z)
        .try_normalized()
        .unwrap_or(Vector3::ZERO);
    p - n * (2.0 * (p - at).dot(n))
}

/// The middle of a line or arc.
pub(crate) fn middle_of(g: &CurveGeometry) -> Option<Point3> {
    match g {
        CurveGeometry::Line(l) => Some(l.start() + l.direction() * 0.5),
        CurveGeometry::Arc(a) => {
            let (x, y) = (a.reference_vector(), a.normal().cross(a.reference_vector()));
            let t = a.start_angle() + a.sweep() / 2.0;
            Some(a.center() + x * (a.radius() * t.cos()) + y * (a.radius() * t.sin()))
        }
        _ => None,
    }
}

/// Whether two curves of one kind are the same shape; `None` for kinds not compared.
fn same_curve(a: &CurveGeometry, b: &CurveGeometry) -> Option<bool> {
    let near = |p: Point3, q: Point3| p.distance_to(q) <= CONTACT_TOL;
    let either = |p: [Point3; 2], q: [Point3; 2]| {
        (near(p[0], q[0]) && near(p[1], q[1])) || (near(p[0], q[1]) && near(p[1], q[0]))
    };
    match (a, b) {
        (CurveGeometry::Line(x), CurveGeometry::Line(y)) => {
            Some(either([x.start(), x.end()], [y.start(), y.end()]))
        }
        (CurveGeometry::Circle(x), CurveGeometry::Circle(y)) => {
            Some(near(x.center(), y.center()) && (x.radius() - y.radius()).abs() <= CONTACT_TOL)
        }
        (CurveGeometry::Arc(x), CurveGeometry::Arc(y)) => Some(
            near(x.center(), y.center())
                && either(
                    [x.start_point(), x.end_point()],
                    [y.start_point(), y.end_point()],
                ),
        ),
        _ => None,
    }
}

/// Whether a curve kind is one of the splines, one of which a smooth constraint needs.
pub(crate) fn spline_kind(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::ControlPointSpline | CurveKind::FittedSpline | CurveKind::FixedSpline
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::PointArg;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }
    fn sketch() -> Sketch {
        Sketch::new("Contact", Matrix4::IDENTITY)
    }
    fn line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
            .unwrap()
    }
    fn circle(s: &mut Sketch, c: Point3, r: f64) -> EntityId {
        s.add_circle_by_center_radius(Some(PointArg::Raw(c)), r)
            .unwrap()
    }
    fn curve(s: &Sketch, id: EntityId) -> CurveGeometry {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.curve.clone(),
            other => panic!("{other:?}"),
        }
    }
    fn refs(s: &Sketch, id: EntityId) -> Vec<EntityId> {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.point_refs.clone(),
            other => panic!("{other:?}"),
        }
    }
    fn at(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id) {
            Some(SketchEntity::Point(q)) => q.point,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_constraint_that_would_break_a_tangency_is_refused() {
        let mut s = sketch();
        let (a, b) = (circle(&mut s, p(0., 0.), 1.), circle(&mut s, p(3., 0.), 2.));
        s.add_radial_dimension(a, p(0., 2.), true).unwrap();
        s.add_radial_dimension(b, p(3., 3.), true).unwrap();
        s.add_tangent(Some(a), Some(b)).unwrap();
        let before = s.positions();
        assert_eq!(
            s.add_concentric(Some(a), Some(b)),
            Err(SketchError::InvalidGeometry("constraint_conflict"))
        );
        assert_eq!(s.positions(), before);
        assert_eq!(s.constraints().len(), 1);
        // Nor do free radii meet both by making one circle of the two.
        let mut free = sketch();
        let (a2, b2) = (
            circle(&mut free, p(0., 0.), 1.),
            circle(&mut free, p(3., 0.), 2.),
        );
        free.add_tangent(Some(a2), Some(b2)).unwrap();
        assert!(free.add_concentric(Some(a2), Some(b2)).is_err());
        // One that the tangency can follow is taken, and both hold.
        let l = line(&mut s, p(-5., -4.), p(5., -4.));
        s.add_tangent(Some(l), Some(b)).unwrap();
        let plan = EditPlan::default();
        assert_eq!(s.constraints().len(), 2);
        assert!(
            s.constraints()
                .iter()
                .all(|c| s.contact_holds(&plan, c) == Some(true))
        );
    }

    #[test]
    fn a_fitted_spline_takes_the_direction_and_curvature_of_its_neighbour() {
        let mut s = sketch();
        let l = line(&mut s, p(-3., 0.), p(0., 0.));
        let points = [p(0., 0.), p(1., 2.), p(3., 1.)].map(crate::creators::SplinePointArg::Raw);
        let sp = s.add_fitted_spline(&points).unwrap();
        s.add_smooth(Some(l), Some(sp)).unwrap();
        let [first, _] = ends(&curve(&s, sp)).unwrap();
        assert!(first.at.distance_to(p(0., 0.)) < 1e-9);
        assert!((first.into - Vector3::X).length() < 1e-9 && first.curvature.length() < 1e-7);
        // The other end takes an arc's curvature; both hold.
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(PointArg::Raw(p(3., 3.))),
                Some(PointArg::Raw(p(3., 1.))),
                1.0,
            )
            .unwrap();
        s.add_smooth(Some(sp), Some(arc)).unwrap();
        let [first, last] = ends(&curve(&s, sp)).unwrap();
        assert!(first.curvature.length() < 1e-7);
        assert!((last.curvature - Vector3::new(0., 0.5, 0.)).length() < 1e-7);
        assert!((last.into - Vector3::new(-1., 0., 0.)).length() < 1e-7);
    }

    #[test]
    fn an_ellipse_touches_lines_circles_and_ellipses() {
        let ellipse = |s: &mut Sketch, c: Point3| {
            s.add_ellipse(
                PointArg::Raw(c),
                c + Vector3::new(4., 0., 0.),
                c + Vector3::new(0., 2., 0.),
            )
            .unwrap()
        };
        let at = |s: &Sketch, id: EntityId| Round::of(&curve(s, id)).unwrap().centre;
        // A line at 45 degrees touches it √(a² + b²)/√2 from the centre.
        let mut s = sketch();
        let e = ellipse(&mut s, p(0., 0.));
        let l = line(&mut s, p(5., 0.), p(0., 5.));
        s.add_tangent(Some(e), Some(l)).unwrap();
        let CurveGeometry::Line(moved) = curve(&s, l) else {
            panic!()
        };
        let away = point_line_distance(p(0., 0.), &moved);
        assert!((away - 10_f64.sqrt()).abs() < 1e-9);
        // The ellipse moves when it is picked second.
        let mut s = sketch();
        let l = line(&mut s, p(-9., 0.), p(9., 0.));
        let e = ellipse(&mut s, p(1., 3.));
        s.add_tangent(Some(l), Some(e)).unwrap();
        assert!(at(&s, e).distance_to(p(1., 2.)) < 1e-9);
        // Its axis lines went along, and a radius takes them with it too.
        let radius = s
            .add_ellipse_minor_radius_dimension(e, p(3., 3.), true)
            .unwrap();
        s.set_dimension_value(radius.id(), 1.).unwrap();
        let round = Round::of(&curve(&s, e)).unwrap();
        assert!((round.axes[1].length() - 1.).abs() < 1e-9);
        // The ellipse dimensioned stays; the line comes to it.
        assert!(round.centre.distance_to(p(1., 2.)) < 1e-9);
        assert_eq!(tangent(&curve(&s, l), &curve(&s, e)), Some(true));
        // Circles beside and inside it.
        for (centre, r, to) in [
            (p(7., 0.), 1., p(5., 0.)),
            (p(0., 4.), 1., p(0., 3.)),
            (p(0., 0.8), 1., p(0., 1.)),
        ] {
            let mut s = sketch();
            let e = ellipse(&mut s, p(0., 0.));
            let c = circle(&mut s, centre, r);
            s.add_tangent(Some(e), Some(c)).unwrap();
            assert!(at(&s, c).distance_to(to) < 1e-7, "{:?}", at(&s, c));
            assert_eq!(tangent(&curve(&s, e), &curve(&s, c)), Some(true));
            assert_eq!(tangent(&curve(&s, c), &curve(&s, e)), Some(true));
        }
        // One beside it on the slant, and the ellipse moving to a circle and an ellipse.
        let mut s = sketch();
        let c = circle(&mut s, p(5., 4.), 1.5);
        let e = ellipse(&mut s, p(0., 0.));
        let f = ellipse(&mut s, p(-9., -3.));
        assert_eq!(tangent(&curve(&s, e), &curve(&s, c)), Some(false));
        s.add_tangent(Some(c), Some(e)).unwrap();
        s.add_tangent(Some(e), Some(f)).unwrap();
        assert_eq!(tangent(&curve(&s, e), &curve(&s, c)), Some(true));
        assert_eq!(tangent(&curve(&s, e), &curve(&s, f)), Some(true));
    }

    #[test]
    fn a_curvature_joint_stays_joined_or_the_edit_is_refused() {
        let made = |s: &mut Sketch| {
            let l = line(s, p(-3., -1.), p(0., 0.));
            let points =
                [p(0., 0.), p(1., 2.), p(3., 1.)].map(crate::creators::SplinePointArg::Raw);
            let sp = s.add_fitted_spline(&points).unwrap();
            s.add_smooth(Some(l), Some(sp)).unwrap();
            (l, sp)
        };
        let mut s = sketch();
        let (l, sp) = made(&mut s);
        s.add_horizontal(Some(l)).unwrap();
        let (a, b) = (ends(&curve(&s, l)).unwrap(), ends(&curve(&s, sp)).unwrap());
        assert!(a[1].at.distance_to(b[0].at) < 1e-9);
        assert!(b[0].into.y.abs() < 1e-7 && b[0].curvature.length() < 1e-7);
        // With a fixed spline the line would have to leave it.
        let mut s = sketch();
        let (l, sp) = made(&mut s);
        s.set_is_fixed(sp, true).unwrap();
        let before = s.positions();
        assert_eq!(s.add_horizontal(Some(l)), Err(conflict()));
        assert_eq!(s.positions(), before);
        assert_eq!(s.constraints().len(), 1);
        // A recorded one is taken as it was.
        s.set_replaying(true);
        s.add_horizontal(Some(l)).unwrap();
        assert_eq!(s.constraints().len(), 2);
    }

    #[test]
    fn a_line_held_by_a_joint_stays_and_the_free_one_turns() {
        for free_first in [true, false] {
            let mut s = sketch();
            let l = line(&mut s, p(-3., -1.), p(0., 0.));
            let points =
                [p(0., 0.), p(1., 2.), p(3., 1.)].map(crate::creators::SplinePointArg::Raw);
            let sp = s.add_fitted_spline(&points).unwrap();
            s.add_smooth(Some(l), Some(sp)).unwrap();
            s.set_is_fixed(sp, true).unwrap();
            let held = s.positions();
            let free = line(&mut s, p(5., 5.), p(9., 5.));
            let (a, b) = if free_first { (free, l) } else { (l, free) };
            s.add_parallel(Some(a), Some(b)).unwrap();
            assert_eq!(s.positions()[..held.len()], held);
            let (CurveGeometry::Line(g), CurveGeometry::Line(h)) = (curve(&s, l), curve(&s, free))
            else {
                panic!("lines")
            };
            assert!(sine(g.direction().normalized(), h.direction().normalized()) < 1e-9);
            assert!(s.contacts().len() == 1 && s.constraints().len() == 2);
        }
    }

    #[test]
    fn every_constraint_of_two_entities_turns_to_the_free_one() {
        use GeometricConstraint as C;
        // A fixed arc from (6, 8) to (-8, 6) mm with a line tangent to its start.
        let base = || {
            let mut s = sketch();
            let arc = s
                .add_arc_by_center_start_sweep(
                    Some(PointArg::Raw(p(0., 0.))),
                    Some(PointArg::Raw(p(0.6, 0.8))),
                    std::f64::consts::FRAC_PI_2,
                )
                .unwrap();
            let held = line(&mut s, p(1.4, 0.2), p(0.6, 0.8));
            s.add_tangent(Some(arc), Some(held)).unwrap();
            s.set_is_fixed(arc, true).unwrap();
            (s, arc, held)
        };
        type Make = fn(&mut Sketch) -> EntityId;
        let free_line: Make = |s| line(s, p(3., 3.), p(5., 3.));
        let free_circle: Make = |s| circle(s, p(3., 3.), 0.7);
        let free_point: Make = |s| s.add_raw_point(p(2., 2.5));
        // The entities as they are picked, and the kind they make.
        type Kind = fn(EntityId, EntityId) -> C;
        let end = |s: &Sketch, l: EntityId| refs(s, l)[0];
        let kinds: [(&str, Make, bool, Kind); 9] = [
            ("parallel", free_line, false, |a, b| C::Parallel {
                first: a,
                second: b,
            }),
            ("perpendicular", free_line, false, |a, b| C::Perpendicular {
                first: a,
                second: b,
            }),
            ("collinear", free_line, false, |a, b| C::Collinear {
                first: a,
                second: b,
            }),
            ("equal", free_line, false, |a, b| C::Equal {
                first: a,
                second: b,
            }),
            ("tangent", free_circle, false, |a, b| C::Tangent {
                first: a,
                second: b,
            }),
            ("coincident points", free_point, true, |a, b| {
                C::Coincident {
                    first: a,
                    second: b,
                }
            }),
            ("level points", free_point, true, |a, b| {
                C::HorizontalPoints {
                    first: a,
                    second: b,
                }
            }),
            ("plumb points", free_point, true, |a, b| C::VerticalPoints {
                first: a,
                second: b,
            }),
            ("symmetric points", free_point, true, |a, b| C::Symmetry {
                first: a,
                second: b,
                line: 0,
            }),
        ];
        let check = |name: &str, s: &mut Sketch, arc: EntityId, c: C| {
            let before = features(&curve(s, arc));
            let c = match c {
                C::Symmetry { first, second, .. } => {
                    let axis = line(s, p(0., -9.), p(0., 9.));
                    s.set_is_fixed(axis, true).unwrap();
                    C::Symmetry {
                        first,
                        second,
                        line: axis,
                    }
                }
                c => c,
            };
            s.add_solved_constraint(c.clone())
                .unwrap_or_else(|e| panic!("{name} {c:?}: {e:?}"));
            assert_eq!(features(&curve(s, arc)), before, "{name}");
            assert_eq!(s.contacts().first().map(|c| c.joined), Some(Some([0, 1])));
            let plan = EditPlan::default();
            let met = s.verify_plan_without(&plan, None, None, &[], &[]);
            assert!(met.is_ok() && s.constraints().len() == 2, "{name}");
            assert!(s.holds_now(&c), "{name} {c:?}");
        };
        for (name, make, points, kind) in kinds {
            for free_first in [true, false] {
                let (mut s, arc, held) = base();
                let free = make(&mut s);
                let tied = if points { end(&s, held) } else { held };
                let c = if free_first {
                    kind(free, tied)
                } else {
                    kind(tied, free)
                };
                check(name, &mut s, arc, c);
            }
        }
        // The kinds whose two entities differ, with the joint on either side.
        let (mut s, arc, held) = base();
        let free = free_point(&mut s);
        check(
            "point on the line",
            &mut s,
            arc,
            C::Coincident {
                first: free,
                second: held,
            },
        );
        let (mut s, arc, held) = base();
        let (tied, free) = (end(&s, held), free_line(&mut s));
        let c = C::Coincident {
            first: tied,
            second: free,
        };
        check("line on the point", &mut s, arc, c);
        let (mut s, arc, held) = base();
        let free = free_point(&mut s);
        let c = C::MidPoint {
            line: held,
            point: free,
        };
        check("point in the middle", &mut s, arc, c);
        let (mut s, arc, held) = base();
        let (tied, free) = (end(&s, held), free_line(&mut s));
        let c = C::MidPoint {
            line: free,
            point: tied,
        };
        check("line about the point", &mut s, arc, c);
        let (mut s, arc, held) = base();
        let free = free_circle(&mut s);
        let c = C::Perpendicular {
            first: held,
            second: free,
        };
        check("circle on the line", &mut s, arc, c);
        let (mut s, arc, _) = base();
        let free = free_line(&mut s);
        let c = C::Perpendicular {
            first: free,
            second: arc,
        };
        check("line through the centre", &mut s, arc, c);
        for free_first in [true, false] {
            let (mut s, arc, _) = base();
            let free = free_circle(&mut s);
            let (first, second) = if free_first { (free, arc) } else { (arc, free) };
            check("concentric", &mut s, arc, C::Concentric { first, second });
            let (mut s, arc, held) = base();
            let points =
                [p(1.4, 0.2), p(3., 1.), p(4., 0.)].map(crate::creators::SplinePointArg::Raw);
            let free = s.add_fitted_spline(&points).unwrap();
            let (first, second) = if free_first {
                (free, held)
            } else {
                (held, free)
            };
            check("smooth", &mut s, arc, C::Smooth { first, second });
        }
    }

    #[test]
    fn the_free_curve_moves_whichever_is_picked_first() {
        for line_first in [true, false] {
            let mut s = sketch();
            let e = s
                .add_ellipse(PointArg::Raw(p(0., 0.)), p(4., 0.), p(0., 2.))
                .unwrap();
            s.set_is_fixed(e, true).unwrap();
            let l = line(&mut s, p(-5., 5.), p(5., 5.));
            let (a, b) = if line_first { (l, e) } else { (e, l) };
            s.add_tangent(Some(a), Some(b)).unwrap();
            let CurveGeometry::Line(g) = curve(&s, l) else {
                panic!("a line")
            };
            assert!((g.start().y - 2.).abs() < 1e-9);
        }
    }

    #[test]
    fn the_second_curve_moves_across_until_it_touches() {
        let mut s = sketch();
        let l = line(&mut s, p(0., 0.), p(10., 0.));
        let c = circle(&mut s, p(4., 5.), 2.);
        s.add_tangent(Some(l), Some(c)).unwrap();
        assert!(centre_of(&curve(&s, c)).unwrap().distance_to(p(4., 2.)) < 1e-9);
        assert!(at(&s, refs(&s, c)[0]).distance_to(p(4., 2.)) < 1e-9);
        let m = line(&mut s, p(0., 9.), p(10., 9.));
        s.add_tangent(Some(c), Some(m)).unwrap();
        let CurveGeometry::Line(g) = curve(&s, m) else {
            panic!("a line")
        };
        assert!((g.start().y - 4.).abs() < 1e-9 && (g.end().y - 4.).abs() < 1e-9);
        let far = circle(&mut s, p(20., 2.), 3.);
        s.add_tangent(Some(c), Some(far)).unwrap();
        assert!(centre_of(&curve(&s, far)).unwrap().distance_to(p(9., 2.)) < 1e-9);
        // A small circle inside a large one touches it from inside.
        let small = circle(&mut s, p(5., 2.), 0.5);
        s.add_tangent(Some(c), Some(small)).unwrap();
        assert!(
            centre_of(&curve(&s, small))
                .unwrap()
                .distance_to(p(5.5, 2.))
                < 1e-9
        );
        // Two lines, and a curve with itself, are refused.
        assert!(s.add_tangent(Some(l), Some(m)).is_err());
        assert!(s.add_tangent(Some(l), Some(l)).is_err());
        assert_eq!(s.constraints().len(), 4);
    }

    #[test]
    fn a_shared_end_stays_when_the_curves_become_tangent() {
        let mut s = sketch();
        let l = line(&mut s, p(0., 0.), p(4., 0.));
        let arc = s
            .add_three_point_arc(
                PointArg::Raw(p(4., 0.)),
                p(5., 3.),
                PointArg::Raw(p(4., 4.)),
            )
            .unwrap();
        s.add_tangent(Some(l), Some(arc)).unwrap();
        let CurveGeometry::Arc(a) = curve(&s, arc) else {
            panic!("an arc")
        };
        // The half circle that goes on from the line.
        assert!(a.center().distance_to(p(4., 2.)) < 1e-9 && (a.radius() - 2.).abs() < 1e-9);
        assert!(a.start_point().distance_to(p(4., 0.)) < 1e-9);
        assert!(a.end_point().distance_to(p(4., 4.)) < 1e-9);
        let m = line(&mut s, p(4., 4.), p(1., 6.));
        s.add_tangent(Some(arc), Some(m)).unwrap();
        let CurveGeometry::Line(g) = curve(&s, m) else {
            panic!("a line")
        };
        assert!(g.start().distance_to(p(4., 4.)) < 1e-9);
        assert!(g.end().distance_to(p(4. - 13f64.sqrt(), 4.)) < 1e-9);
    }

    #[test]
    fn a_control_spline_takes_the_direction_and_curvature_of_its_neighbour() {
        for from_end in [false, true] {
            let mut s = sketch();
            let c = s
                .add_three_point_arc(
                    PointArg::Raw(p(2., 0.)),
                    p(2f64.sqrt(), 2f64.sqrt()),
                    PointArg::Raw(p(0., 2.)),
                )
                .unwrap();
            let mut pts = [
                p(0., 2.),
                p(-1., 3.),
                p(-2., 3.),
                p(-3., 2.),
                p(-4., 5.),
                p(-5., 5.),
            ];
            if from_end {
                pts.reverse();
            }
            let points: Vec<_> = pts
                .iter()
                .map(|q| crate::creators::SplinePointArg::Raw(*q))
                .collect();
            let sp = s.add_control_point_spline(&points, 3).unwrap();
            // The spline picked first still is the one that bends.
            s.add_smooth(Some(sp), Some(c)).unwrap();
            let g = curve(&s, sp);
            let end = ends(&g).unwrap()[usize::from(from_end)];
            assert!(end.at.distance_to(p(0., 2.)) < 1e-9);
            assert!(end.into.x < 0. && end.into.y.abs() < 1e-9);
            assert!((end.curvature.y + 0.5).abs() < 1e-9 && end.curvature.x.abs() < 1e-9);
            let l = line(&mut s, p(-1., 9.), p(4., 9.));
            assert!(s.add_smooth(Some(l), Some(c)).is_err());
        }
    }

    #[test]
    fn mirrored_and_aligned_entities_follow_later_moves() {
        let mut s = sketch();
        let axis = line(&mut s, p(0., -5.), p(0., 5.));
        let one = line(&mut s, p(1., 0.), p(3., 1.));
        let two = line(&mut s, p(-6., 2.), p(-4., 0.));
        s.add_symmetry(Some(one), Some(two), Some(axis)).unwrap();
        let CurveGeometry::Line(g) = curve(&s, two) else {
            panic!("a line")
        };
        assert!(g.start().distance_to(p(-3., 1.)) < 1e-9);
        assert!(g.end().distance_to(p(-1., 0.)) < 1e-9);
        let c1 = circle(&mut s, p(5., 5.), 1.);
        let c2 = circle(&mut s, p(-4., 4.), 3.);
        s.add_symmetry(Some(c1), Some(c2), Some(axis)).unwrap();
        assert!(centre_of(&curve(&s, c2)).unwrap().distance_to(p(-5., 5.)) < 1e-9);
        assert!((radius_of(&curve(&s, c2)).unwrap() - 1.).abs() < 1e-9);
        assert!(s.add_symmetry(Some(one), Some(c1), Some(axis)).is_err());

        let a = s.add_point(Some(p(2., 7.))).unwrap();
        let b = s.add_point(Some(p(4., 9.))).unwrap();
        s.add_horizontal_points(Some(a), Some(b)).unwrap();
        assert!(at(&s, b).distance_to(p(4., 7.)) < 1e-9);
        let d = s.add_point(Some(p(-1., -1.))).unwrap();
        s.add_vertical_points(Some(a), Some(d)).unwrap();
        assert!(at(&s, d).distance_to(p(2., -1.)) < 1e-9);
        let m = s.add_point(Some(p(9., 9.))).unwrap();
        s.add_mid_point(Some(m), Some(one)).unwrap();
        assert!(at(&s, m).distance_to(p(2., 0.5)) < 1e-9);
        // A longer line takes its middle point along.
        let ends = refs(&s, one);
        let d = s
            .add_distance_dimension(
                ends[0],
                ends[1],
                crate::DimensionOrientations::Horizontal,
                p(0., 0.),
                true,
            )
            .unwrap();
        s.set_dimension_value(d.id(), 4.).unwrap();
        assert!(at(&s, m).distance_to(p(3., 0.5)) < 1e-9);
    }

    #[test]
    fn a_drag_moves_what_is_free_and_holds_the_rest() {
        // A rectangle with level and upright sides, one of them 3 long.
        let mut s = sketch();
        let c = [p(0., 0.), p(4., 0.), p(4., 2.), p(0., 2.)];
        let sides: Vec<EntityId> = (0..4).map(|i| line(&mut s, c[i], c[(i + 1) % 4])).collect();
        for i in 0..4 {
            let (e, b) = (refs(&s, sides[i])[1], refs(&s, sides[(i + 1) % 4])[0]);
            s.add_coincident(Some(e), Some(b)).unwrap();
        }
        for (i, side) in sides.iter().enumerate() {
            if i % 2 == 0 {
                s.add_horizontal(Some(*side)).unwrap();
            } else {
                s.add_vertical(Some(*side)).unwrap();
            }
        }
        let corner = refs(&s, sides[1])[1];
        assert!(s.drag(corner, p(4., 2.), p(5., 3.)).unwrap());
        assert!(at(&s, corner).distance_to(p(5., 3.)) < 1e-6);
        let CurveGeometry::Line(top) = curve(&s, sides[2]) else {
            panic!("a line")
        };
        assert!((top.start().y - 3.).abs() < 1e-6 && (top.end().y - 3.).abs() < 1e-6);
        // A driven width stays while the corner goes up.
        let ends = refs(&s, sides[0]);
        s.add_distance_dimension(
            ends[0],
            ends[1],
            crate::DimensionOrientations::Aligned,
            p(1., -1.),
            true,
        )
        .unwrap();
        s.set_is_fixed(ends[0], true).unwrap();
        s.drag(corner, p(5., 3.), p(5., 4.)).unwrap();
        assert!(at(&s, corner).distance_to(p(5., 4.)) < 1e-6);
        assert!(!s.drag(ends[0], p(0., 0.), p(1., 1.)).unwrap());
        assert!(at(&s, ends[0]).distance_to(p(0., 0.)) < 1e-12);
    }

    #[test]
    fn touching_curves_stay_in_touch_after_drags_and_dimensions() {
        let mut s = sketch();
        let l = line(&mut s, p(0., 0.), p(10., 0.));
        let c = circle(&mut s, p(4., 5.), 2.);
        s.add_tangent(Some(l), Some(c)).unwrap();
        let touch = |s: &Sketch| tangent(&curve(s, l), &curve(s, c)) == Some(true);
        assert!(s.drag(l, p(5., 0.), p(5., 1.)).unwrap());
        assert!(touch(&s));
        assert!(centre_of(&curve(&s, c)).unwrap().distance_to(p(4., 3.)) < 1e-6);
        // A larger circle moves off the line it touches.
        let d = s.add_radial_dimension(c, p(9., 9.), true).unwrap();
        s.set_dimension_value(d.id(), 3.).unwrap();
        assert!(touch(&s));
        // With the circle fixed the line cannot leave it.
        s.set_is_fixed(c, true).unwrap();
        assert!(!s.drag(l, p(5., 1.), p(5., 0.)).unwrap());
        assert!(touch(&s));
        // A mirrored circle follows its original.
        let axis = line(&mut s, p(20., -5.), p(20., 5.));
        let one = circle(&mut s, p(24., 0.), 1.);
        let two = circle(&mut s, p(15., 1.), 2.);
        s.add_symmetry(Some(one), Some(two), Some(axis)).unwrap();
        assert!(s.drag(one, p(25., 0.), p(26., 0.)).unwrap());
        assert!((radius_of(&curve(&s, two)).unwrap() - 2.).abs() < 1e-9);
    }

    #[test]
    fn a_dragged_rim_sets_the_radius_and_a_free_line_goes_along() {
        let mut s = sketch();
        let c = circle(&mut s, p(1., 1.), 2.);
        assert!(s.drag(c, p(3., 1.), p(4., 1.)).unwrap());
        assert!((radius_of(&curve(&s, c)).unwrap() - 3.).abs() < 1e-12);
        let centre = refs(&s, c)[0];
        assert!(s.drag(centre, p(1., 1.), p(2., 5.)).unwrap());
        assert!(centre_of(&curve(&s, c)).unwrap().distance_to(p(2., 5.)) < 1e-6);
        s.add_radial_dimension(c, p(9., 9.), true).unwrap();
        assert!(!s.drag(c, p(5., 5.), p(6., 5.)).unwrap());
        let l = line(&mut s, p(0., 0.), p(4., 0.));
        assert!(s.drag(l, p(2., 0.), p(3., 1.)).unwrap());
        let CurveGeometry::Line(g) = curve(&s, l) else {
            panic!("a line")
        };
        assert!(g.start().distance_to(p(1., 1.)) < 1e-9);
        assert!(g.end().distance_to(p(5., 1.)) < 1e-9);
        assert!(s.drag(9999, p(0., 0.), p(1., 0.)).is_err());
    }
}
