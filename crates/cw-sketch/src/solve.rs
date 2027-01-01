//! Local solving for the constraint creators and the dimension value setter. Creating a
//! constraint or driving a dimension moves geometry to satisfy it; the rules are the
//! measured ones (§22.5): the first entity stays where it is and the second one moves —
//! parallel and perpendicular rotate the second line about its midpoint keeping its
//! length, equal keeps the second line's start and sets its length, horizontal and vertical
//! keep the line's midpoint and length, coincident translates the second point's curves (or
//! the second curve) rigidly onto the first point. For spatial coincidence on a line or circle,
//! a free point moves to its projection instead. A move is planned in full, the curves sharing a
//! moved point follow it (`edit_plan`), and every existing constraint and driving dimension
//! on the moved entities is checked against the planned geometry; a conflict rejects the
//! whole operation with code 3 and leaves the sketch — including earlier accepted edits —
//! as it was.

use cw_geom::Ellipse3D;
use cw_math::{Matrix4, Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::contact::middle_of;
use crate::dimensions::{
    DimensionId, DimensionKind, DimensionOrientations, concentric_value, offset_between_lines,
    point_line_distance,
};
use crate::edit_plan::EditPlan;
use crate::entity::{CurveGeometry, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, scale_about_point, transform_curve};
use crate::trim::nearest_on_carrier;

/// The tolerance a solved or re-checked relation must meet (lengths in cm, angles as the
/// sine or cosine of the deviation).
const SOLVE_TOL: f64 = 1e-9;

/// The tolerance within which a sketch point is taken to sit on a curve's defining point.
const FEATURE_TOL: f64 = 1e-6;

fn conflict() -> SketchError {
    SketchError::InvalidGeometry("constraint_conflict")
}

/// The defining points of a curve in a fixed order (line ends; arc centre and ends; circle
/// and ellipse centre; elliptical-arc centre and ends; control and fit points), used to
/// carry the sketch points that sit on them through a reshape.
pub(crate) fn features(g: &CurveGeometry) -> Vec<Point3> {
    match g {
        CurveGeometry::Line(l) => vec![l.start(), l.end()],
        CurveGeometry::Arc(a) => vec![a.center(), a.start_point(), a.end_point()],
        CurveGeometry::Circle(c) => vec![c.center()],
        CurveGeometry::Ellipse(e) => vec![e.center()],
        CurveGeometry::EllipticalArc(e) => {
            let m = e.major_axis();
            let minor = e.normal().cross(m).normalized();
            let at = |t: f64| {
                e.center() + m * (e.major_radius() * t.cos()) + minor * (e.minor_radius() * t.sin())
            };
            vec![
                e.center(),
                at(e.start_angle()),
                at(e.start_angle() + e.sweep()),
            ]
        }
        CurveGeometry::Conic { control_points, .. }
        | CurveGeometry::ControlPointSpline { control_points, .. } => control_points.clone(),
        CurveGeometry::FittedSpline { fit_points, .. } => fit_points.clone(),
        CurveGeometry::FixedSpline {
            control_points,
            fit_points,
            ..
        } => control_points.iter().chain(fit_points).copied().collect(),
    }
}

/// The line through the midpoint of `line`, with the same length, along `dir` (unit).
fn line_along(line: &SketchLine, dir: Vector3) -> SketchLine {
    let mid = line.start() + line.direction() * 0.5;
    let half = line.direction().length() / 2.0;
    SketchLine::new(mid - dir * half, mid + dir * half)
}

/// `target` (unit) or its opposite, whichever is nearer the direction of `line`.
fn aligned(target: Vector3, line: &SketchLine) -> Vector3 {
    if target.dot(line.direction()) < 0.0 {
        -target
    } else {
        target
    }
}

/// The unit in-plane perpendicular of `d` (sketch +Z × d).
fn perp(d: Vector3) -> Vector3 {
    Vector3::Z.cross(d).normalized()
}

/// The direction in the two lines' plane pointing toward the second
/// line and perpendicular to the first. Parallel lines need a stable plane.
fn spatial_perp(axis: Vector3, other: Vector3) -> Vector3 {
    let d = other.normalized();
    let projected = d - axis * d.dot(axis);
    if projected.length() > SOLVE_TOL {
        projected.normalized()
    } else if axis.cross(Vector3::Z).length() > SOLVE_TOL {
        (axis * axis.z - Vector3::Z).normalized()
    } else {
        Vector3::X
    }
}

/// The sine of the angle between two directions.
fn sin_between(a: Vector3, b: Vector3) -> f64 {
    a.cross(b).length() / (a.length() * b.length())
}

/// The centre of a circle, arc, ellipse or elliptical arc.
pub(crate) fn centre_of(g: &CurveGeometry) -> Option<Point3> {
    match g {
        CurveGeometry::Arc(a) => Some(a.center()),
        CurveGeometry::Circle(c) => Some(c.center()),
        CurveGeometry::Ellipse(e) => Some(e.center()),
        CurveGeometry::EllipticalArc(e) => Some(e.center()),
        _ => None,
    }
}

/// The radius of a circle or arc.
pub(crate) fn radius_of(g: &CurveGeometry) -> Option<f64> {
    match g {
        CurveGeometry::Arc(a) => Some(a.radius()),
        CurveGeometry::Circle(c) => Some(c.radius()),
        _ => None,
    }
}

impl Sketch {
    /// The curve `id` as the plan leaves it.
    fn planned_curve(&self, plan: &EditPlan, id: EntityId) -> Option<SketchCurve> {
        match plan.current(self, id) {
            Some(SketchEntity::Curve(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// The line `id` as the plan leaves it.
    fn planned_line(&self, plan: &EditPlan, id: EntityId) -> Option<SketchLine> {
        match self.planned_curve(plan, id)?.curve {
            CurveGeometry::Line(l) => Some(l),
            _ => None,
        }
    }

    /// The point `id` as the plan leaves it.
    fn planned_point(&self, plan: &EditPlan, id: EntityId) -> Option<Point3> {
        match plan.current(self, id) {
            Some(SketchEntity::Point(p)) => Some(p.point),
            _ => None,
        }
    }

    /// Plan new geometry for the curve `id`: the sketch points sitting on its defining
    /// points follow them. A fixed curve refuses to change.
    pub(crate) fn plan_reshape(
        &self,
        plan: &mut EditPlan,
        id: EntityId,
        geometry: CurveGeometry,
    ) -> Result<(), SketchError> {
        let curve = self.planned_curve(plan, id).ok_or(conflict())?;
        if curve.is_fixed {
            return Err(SketchError::EditInput("blocked_by_fixed"));
        }
        let old = features(&curve.curve);
        let new = features(&geometry);
        if old.len() == new.len() {
            for r in &curve.point_refs {
                let Some(p) = self.planned_point(plan, *r) else {
                    continue;
                };
                let nearest = old
                    .iter()
                    .enumerate()
                    .map(|(i, f)| (i, f.distance_to(p)))
                    .min_by(|x, y| x.1.total_cmp(&y.1));
                if let Some((i, d)) = nearest
                    && d <= FEATURE_TOL
                    && new[i].distance_to(p) > 0.0
                {
                    plan.move_point(self, *r, new[i])?;
                }
            }
        }
        if let (CurveGeometry::Ellipse(from), CurveGeometry::Ellipse(to)) =
            (&curve.curve, &geometry)
        {
            self.plan_ellipse_axes(plan, &curve.helper_lines, from, to)?;
        }
        let mut reshaped = curve;
        reshaped.curve = geometry;
        plan.set(SketchEntity::Curve(reshaped));
        Ok(())
    }

    /// Plan the ends of an ellipse's axis lines onto the ellipse `to` it becomes.
    fn plan_ellipse_axes(
        &self,
        plan: &mut EditPlan,
        lines: &[EntityId],
        from: &Ellipse3D,
        to: &Ellipse3D,
    ) -> Result<(), SketchError> {
        let frame = |e: &Ellipse3D| {
            let u = e.major_axis().normalized();
            (u, e.normal().cross(u).normalized())
        };
        let ((u, v), (s, t)) = (frame(from), frame(to));
        // The axes may trade places when a radius changes: an end keeps its direction then.
        let turned = u.cross(s).length() > SOLVE_TOL && u.cross(t).length() > SOLVE_TOL;
        for line in lines {
            let Some(c) = self.planned_curve(plan, *line) else {
                continue;
            };
            for r in &c.point_refs {
                let Some(p) = self.planned_point(plan, *r) else {
                    continue;
                };
                let d = p - from.center();
                if d.length() <= SOLVE_TOL {
                    continue;
                }
                let d = d.normalized();
                let d = if turned {
                    s * d.dot(u) + t * d.dot(v)
                } else {
                    d
                };
                let reach = (d.dot(s) / to.major_radius()).hypot(d.dot(t) / to.minor_radius());
                plan.move_point(self, *r, to.center() + d * (1.0 / reach))?;
            }
        }
        Ok(())
    }

    /// Plan a rigid transform of the curve `id` (its points follow).
    pub(crate) fn plan_curve_transform(
        &self,
        plan: &mut EditPlan,
        id: EntityId,
        m: &Matrix4,
    ) -> Result<(), SketchError> {
        let curve = self.planned_curve(plan, id).ok_or(conflict())?;
        let geometry = transform_curve(&curve.curve, m)?;
        self.plan_reshape(plan, id, geometry)
    }

    /// Plan the point `id` at `to`.
    fn plan_point(&self, plan: &mut EditPlan, id: EntityId, to: Point3) -> Result<(), SketchError> {
        plan.move_point(self, id, to)
    }

    /// Is the constraint satisfied by the planned geometry? `None` when the crate does not
    /// evaluate this kind.
    fn constraint_holds(&self, plan: &EditPlan, c: &GeometricConstraint) -> Option<bool> {
        match c {
            GeometricConstraint::Parallel { first, second } => {
                let (a, b) = (
                    self.planned_line(plan, *first)?,
                    self.planned_line(plan, *second)?,
                );
                Some(sin_between(a.direction(), b.direction()) <= SOLVE_TOL)
            }
            GeometricConstraint::Perpendicular { first, second } => {
                let a = self.planned_line(plan, *first)?;
                let b = self.planned_curve(plan, *second)?;
                match &b.curve {
                    CurveGeometry::Line(l) => {
                        let cos = a.direction().dot(l.direction())
                            / (a.direction().length() * l.direction().length());
                        Some(cos.abs() <= SOLVE_TOL)
                    }
                    g => Some(point_line_distance(centre_of(g)?, &a) <= SOLVE_TOL),
                }
            }
            GeometricConstraint::Equal { first, second } => {
                let (a, b) = (
                    self.planned_curve(plan, *first)?,
                    self.planned_curve(plan, *second)?,
                );
                match (&a.curve, &b.curve) {
                    (CurveGeometry::Line(x), CurveGeometry::Line(y)) => {
                        Some((x.direction().length() - y.direction().length()).abs() <= SOLVE_TOL)
                    }
                    (x, y) => Some((radius_of(x)? - radius_of(y)?).abs() <= SOLVE_TOL),
                }
            }
            GeometricConstraint::Horizontal { line } => {
                let l = self.planned_line(plan, *line)?;
                Some(sin_between(l.direction(), Vector3::X) <= SOLVE_TOL)
            }
            GeometricConstraint::Vertical { line } => {
                let l = self.planned_line(plan, *line)?;
                Some(sin_between(l.direction(), Vector3::Y) <= SOLVE_TOL)
            }
            GeometricConstraint::Collinear { first, second } => {
                let (a, b) = (
                    self.planned_line(plan, *first)?,
                    self.planned_line(plan, *second)?,
                );
                Some(
                    point_line_distance(b.start(), &a) <= SOLVE_TOL
                        && point_line_distance(b.end(), &a) <= SOLVE_TOL,
                )
            }
            GeometricConstraint::Concentric { first, second } => {
                let a = centre_of(&self.planned_curve(plan, *first)?.curve)?;
                let b = centre_of(&self.planned_curve(plan, *second)?.curve)?;
                Some(a.distance_to(b) <= SOLVE_TOL)
            }
            GeometricConstraint::MidPoint { line, point } => {
                let middle = middle_of(&self.planned_curve(plan, *line)?.curve)?;
                let p = self.planned_point(plan, *point)?;
                Some(p.distance_to(middle) <= SOLVE_TOL)
            }
            GeometricConstraint::HorizontalPoints { .. }
            | GeometricConstraint::VerticalPoints { .. } => self.contact_holds(plan, c),
            GeometricConstraint::Coincident { first, second } => {
                let p = self.planned_point(plan, *first)?;
                match plan.current(self, *second)? {
                    SketchEntity::Point(q) => Some(p.distance_to(q.point) <= SOLVE_TOL),
                    SketchEntity::Curve(c) => {
                        Some(nearest_on_carrier(&c.curve, p)?.distance_to(p) <= SOLVE_TOL)
                    }
                    SketchEntity::Text(_) => Some(false),
                }
            }
            _ => None,
        }
    }

    /// Whether the planned geometry meets a constraint: what every solve and every check
    /// goes by. `None` for a kind that is not checked.
    pub(crate) fn is_met(&self, plan: &EditPlan, c: &GeometricConstraint) -> Option<bool> {
        self.constraint_holds(plan, c)
            .or_else(|| self.contact_holds(plan, c))
    }

    /// Whether the geometry meets a constraint as it is.
    #[cfg(test)]
    pub(crate) fn holds_now(&self, c: &GeometricConstraint) -> bool {
        self.is_met(&EditPlan::default(), c) == Some(true)
    }

    /// Where a point coincident with the entity `id` belongs, given its position `p`: the
    /// point itself for a sketch point, the nearest point of a line's infinite extension,
    /// or the nearest point of a circle or arc's full circle. `None` for kinds the crate
    /// does not evaluate.
    fn coincident_target(&self, plan: &EditPlan, id: EntityId, p: Point3) -> Option<Point3> {
        match plan.current(self, id)? {
            SketchEntity::Point(q) => Some(q.point),
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Line(l) => {
                    let d = l.direction();
                    if d.length() <= SOLVE_TOL {
                        return None;
                    }
                    let d = d.normalized();
                    Some(l.start() + d * (p - l.start()).dot(d))
                }
                g => {
                    let centre = centre_of(g)?;
                    let r = radius_of(g)?;
                    let v = p - centre;
                    if v.length() <= SOLVE_TOL {
                        return None;
                    }
                    Some(centre + v.normalized() * r)
                }
            },
            SketchEntity::Text(_) => None,
        }
    }

    /// Keep every coincident constraint held under the plan: a point coincident with a
    /// point the plan moves follows it, and a point coincident with a curve the plan
    /// reshapes moves onto the new curve. Repeats until nothing more moves, so chains of
    /// coincident points travel together.
    pub(crate) fn propagate_coincident(&self, plan: &mut EditPlan) -> Result<(), SketchError> {
        // Each pass moves at least one more point, so the passes are bounded by the
        // number of constraints.
        for _ in 0..=self.constraints.len() {
            let mut changed = false;
            for c in &self.constraints {
                let GeometricConstraint::Coincident { first, second } = c else {
                    continue;
                };
                let Some(p) = self.planned_point(plan, *first) else {
                    continue;
                };
                let second_is_point =
                    matches!(plan.current(self, *second), Some(SketchEntity::Point(_)));
                if second_is_point {
                    let Some(q) = self.planned_point(plan, *second) else {
                        continue;
                    };
                    if p.distance_to(q) <= 0.0 {
                        continue;
                    }
                    match (plan.moves_point(*first), plan.moves_point(*second)) {
                        (true, false) => plan.move_point(self, *second, p)?,
                        (false, true) => plan.move_point(self, *first, q)?,
                        _ => continue,
                    }
                    changed = true;
                } else if plan.planned(*second).is_some() && !plan.moves_point(*first) {
                    let Some(on) = self.coincident_target(plan, *second, p) else {
                        continue;
                    };
                    if p.distance_to(on) <= SOLVE_TOL {
                        continue;
                    }
                    plan.move_point(self, *first, on)?;
                    changed = true;
                }
            }
            changed |= self.follow_pairs(plan)?;
            if !changed {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Plan the geometry change that satisfies `c` (the second entity moves).
    fn plan_satisfy(
        &self,
        plan: &mut EditPlan,
        c: &GeometricConstraint,
    ) -> Result<(), SketchError> {
        match c {
            GeometricConstraint::Parallel { first, second } => {
                let a = self.planned_line(plan, *first).ok_or(conflict())?;
                let b = self.planned_line(plan, *second).ok_or(conflict())?;
                let dir = aligned(a.direction().normalized(), &b);
                self.plan_reshape(plan, *second, CurveGeometry::Line(line_along(&b, dir)))
            }
            GeometricConstraint::Perpendicular { first, second } => {
                let b = self.planned_curve(plan, *second).ok_or(conflict())?;
                let Some(a) = self.planned_line(plan, *first) else {
                    // The line moves across onto the centre of the round curve.
                    let round = self.planned_curve(plan, *first).ok_or(conflict())?;
                    let centre = centre_of(&round.curve).ok_or(conflict())?;
                    let l = self.planned_line(plan, *second).ok_or(conflict())?;
                    let d = l.direction().normalized();
                    let foot = l.start() + d * (centre - l.start()).dot(d);
                    let shift = Matrix4::from_translation(centre - foot);
                    return self.plan_curve_transform(plan, *second, &shift);
                };
                match &b.curve {
                    CurveGeometry::Line(l) => {
                        // The nearest perpendicular in space is the projection
                        // onto the plane normal to the fixed line.
                        let axis = a.direction().normalized();
                        let dir = if !b.is2d()
                            || !crate::entity::line_is_in_sketch_plane(a.start(), a.end())
                        {
                            spatial_perp(axis, l.direction())
                        } else {
                            aligned(perp(axis), l)
                        };
                        self.plan_reshape(plan, *second, CurveGeometry::Line(line_along(l, dir)))
                    }
                    g => {
                        // A line perpendicular to a circular or elliptical curve passes
                        // through its centre: the curve moves onto the line.
                        let centre = centre_of(g).ok_or(conflict())?;
                        let d = a.direction().normalized();
                        let foot = a.start() + d * (centre - a.start()).dot(d);
                        self.plan_curve_transform(
                            plan,
                            *second,
                            &Matrix4::from_translation(foot - centre),
                        )
                    }
                }
            }
            GeometricConstraint::Equal { first, second } => {
                let a = self.planned_curve(plan, *first).ok_or(conflict())?;
                let b = self.planned_curve(plan, *second).ok_or(conflict())?;
                match (&a.curve, &b.curve) {
                    (CurveGeometry::Line(x), CurveGeometry::Line(y)) => {
                        if y.is_zero_length() {
                            return Err(conflict());
                        }
                        let end = y.start() + y.direction().normalized() * x.direction().length();
                        self.plan_reshape(
                            plan,
                            *second,
                            CurveGeometry::Line(SketchLine::new(y.start(), end)),
                        )
                    }
                    (x, y) => {
                        let (ra, rb) = (
                            radius_of(x).ok_or(conflict())?,
                            radius_of(y).ok_or(conflict())?,
                        );
                        let centre = centre_of(y).ok_or(conflict())?;
                        let geometry = transform_curve(y, &scale_about_point(centre, ra / rb))?;
                        self.plan_reshape(plan, *second, geometry)
                    }
                }
            }
            GeometricConstraint::Horizontal { line } | GeometricConstraint::Vertical { line } => {
                let l = self.planned_line(plan, *line).ok_or(conflict())?;
                let axis = if matches!(c, GeometricConstraint::Horizontal { .. }) {
                    Vector3::X
                } else {
                    Vector3::Y
                };
                self.plan_reshape(
                    plan,
                    *line,
                    CurveGeometry::Line(line_along(&l, aligned(axis, &l))),
                )
            }
            GeometricConstraint::Collinear { first, second } => {
                let a = self.planned_line(plan, *first).ok_or(conflict())?;
                let b = self.planned_line(plan, *second).ok_or(conflict())?;
                let d = aligned(a.direction().normalized(), &b);
                if !crate::entity::line_is_in_sketch_plane(a.start(), a.end())
                    || !crate::entity::line_is_in_sketch_plane(b.start(), b.end())
                {
                    // Preserve the original distance along the moving line
                    // from the projection of the other line's start.
                    let old = b.direction().normalized();
                    let start = a.start() + d * (b.start() - a.start()).dot(old);
                    let line = SketchLine::new(start, start + d * b.direction().length());
                    return self.plan_reshape(plan, *second, CurveGeometry::Line(line));
                }
                let turned = line_along(&b, d);
                let mid = turned.start() + turned.direction() * 0.5;
                let ad = a.direction().normalized();
                let foot = a.start() + ad * (mid - a.start()).dot(ad);
                let shift = foot - mid;
                self.plan_reshape(
                    plan,
                    *second,
                    CurveGeometry::Line(SketchLine::new(
                        turned.start() + shift,
                        turned.end() + shift,
                    )),
                )
            }
            GeometricConstraint::Concentric { first, second } => {
                let one = self.planned_curve(plan, *first).ok_or(conflict())?;
                let two = self.planned_curve(plan, *second).ok_or(conflict())?;
                let a = centre_of(&one.curve).ok_or(conflict())?;
                let b = centre_of(&two.curve).ok_or(conflict())?;
                // Retain the spatial arc's defining points when a free
                // circle can translate without changing the arc plane.
                let preserve_arc = matches!(one.curve, CurveGeometry::Circle(_))
                    && matches!(two.curve, CurveGeometry::Arc(_))
                    && !two.is2d();
                if !one.is_fixed && (two.is_fixed || preserve_arc) {
                    self.plan_curve_transform(plan, *first, &Matrix4::from_translation(b - a))
                } else {
                    self.plan_curve_transform(plan, *second, &Matrix4::from_translation(a - b))
                }
            }
            GeometricConstraint::Coincident { first, second } => {
                let Some(p) = self.planned_point(plan, *first) else {
                    // The point moves onto the curve, with the curves that use it.
                    let c = self.planned_curve(plan, *first).ok_or(conflict())?;
                    let p = self.planned_point(plan, *second).ok_or(conflict())?;
                    let on = nearest_on_carrier(&c.curve, p).ok_or(conflict())?;
                    return self.plan_point(plan, *second, on);
                };
                match plan.current(self, *second).cloned() {
                    Some(SketchEntity::Point(q)) => {
                        // The second point travels with the curves that use it, each
                        // translated rigidly; a free point moves alone.
                        let shift = Matrix4::from_translation(p - q.point);
                        let users: Vec<EntityId> = self
                            .iter()
                            .filter_map(|e| match plan.current(self, e.id()) {
                                Some(SketchEntity::Curve(c)) if c.point_refs.contains(second) => {
                                    Some(c.id)
                                }
                                _ => None,
                            })
                            .collect();
                        if users.is_empty() {
                            return self.plan_point(plan, *second, p);
                        }
                        for user in users {
                            self.plan_curve_transform(plan, user, &shift)?;
                        }
                        Ok(())
                    }
                    Some(SketchEntity::Curve(c)) => {
                        let on = nearest_on_carrier(&c.curve, p).ok_or(conflict())?;
                        let free = matches!(plan.current(self,*first),Some(SketchEntity::Point(q))
                            if !q.is_fixed && (!q.is2d() || !c.is2d()));
                        if free && matches!(c.curve, CurveGeometry::Line(_) | CurveGeometry::Circle(_))
                            && !self.iter().any(|e| {
                                matches!(e, SketchEntity::Curve(user) if user.point_refs.contains(first))
                            }) {
                            return self.plan_point(plan, *first, on);
                        }
                        // Otherwise translate the curve onto the point.
                        self.plan_curve_transform(plan, *second, &Matrix4::from_translation(p - on))
                    }
                    _ => Err(conflict()),
                }
            }
            GeometricConstraint::MidPoint { line, point } => {
                if let Some(p) = self.planned_point(plan, *line) {
                    // The curve moves with its middle to the point.
                    let curve = self.planned_curve(plan, *point).ok_or(conflict())?;
                    let middle = middle_of(&curve.curve).ok_or(conflict())?;
                    let shift = Matrix4::from_translation(p - middle);
                    return self.plan_curve_transform(plan, *point, &shift);
                }
                // The point moves to the line's middle.
                let curve = self.planned_curve(plan, *line).ok_or(conflict())?;
                let middle = middle_of(&curve.curve).ok_or(conflict())?;
                self.plan_point(plan, *point, middle)
            }
            GeometricConstraint::Tangent { .. }
            | GeometricConstraint::Smooth { .. }
            | GeometricConstraint::Symmetry { .. }
            | GeometricConstraint::HorizontalPoints { .. }
            | GeometricConstraint::VerticalPoints { .. } => self.plan_contact(plan, c),
            _ => Ok(()),
        }
    }

    /// The value a dimension with text position `text` measures on the planned geometry;
    /// `None` for kinds the crate does not re-measure.
    pub(crate) fn measure_dimension(
        &self,
        plan: &EditPlan,
        kind: &DimensionKind,
        text: Point3,
    ) -> Option<f64> {
        match kind {
            DimensionKind::Linear {
                entity_one,
                entity_two,
                orientation,
            } => {
                let (p1, p2) = (
                    self.planned_point(plan, *entity_one)?,
                    self.planned_point(plan, *entity_two)?,
                );
                Some(match orientation {
                    DimensionOrientations::Aligned => p1.distance_to(p2),
                    DimensionOrientations::Horizontal => (p2.x - p1.x).abs(),
                    DimensionOrientations::Vertical => (p2.y - p1.y).abs(),
                })
            }
            DimensionKind::Offset { line, entity_two }
            | DimensionKind::LinearDiameter { line, entity_two } => {
                let l = self.planned_line(plan, *line)?;
                let diameter = matches!(kind, DimensionKind::LinearDiameter { .. });
                let d = match plan.current(self, *entity_two)? {
                    SketchEntity::Point(p) => point_line_distance(p.point, &l),
                    SketchEntity::Curve(c) => match &c.curve {
                        CurveGeometry::Line(o) if diameter => point_line_distance(o.start(), &l),
                        CurveGeometry::Line(o) => offset_between_lines(&l, o, text)?,
                        _ => return None,
                    },
                    SketchEntity::Text(_) => return None,
                };
                Some(if diameter { 2.0 * d } else { d })
            }
            DimensionKind::Angular {
                line_one,
                line_two,
                supplementary,
            } => {
                let (a, b) = (
                    self.planned_line(plan, *line_one)?,
                    self.planned_line(plan, *line_two)?,
                );
                let theta = a.direction().angle_to(b.direction());
                Some(if *supplementary {
                    std::f64::consts::PI - theta
                } else {
                    theta
                })
            }
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                supplementary,
            } => {
                let v = self.planned_point(plan, *vertex)?;
                let theta = (self.planned_point(plan, *first)? - v)
                    .angle_to(self.planned_point(plan, *second)? - v);
                Some(if *supplementary {
                    std::f64::consts::PI - theta
                } else {
                    theta
                })
            }
            DimensionKind::Diameter { entity } => {
                Some(2.0 * radius_of(&self.planned_curve(plan, *entity)?.curve)?)
            }
            DimensionKind::Radial { entity } => {
                radius_of(&self.planned_curve(plan, *entity)?.curve)
            }
            DimensionKind::EllipseMajorRadius { ellipse } => {
                Some(self.planned_curve(plan, *ellipse)?.ellipse_radii()?.0)
            }
            DimensionKind::EllipseMinorRadius { ellipse } => {
                Some(self.planned_curve(plan, *ellipse)?.ellipse_radii()?.1)
            }
            DimensionKind::ConcentricCircle {
                circle_one,
                circle_two,
            } => concentric_value(
                &self.planned_curve(plan, *circle_one)?,
                &self.planned_curve(plan, *circle_two)?,
                text,
            ),
            DimensionKind::TangentDistance { .. } | DimensionKind::OffsetCurves { .. } => None,
        }
    }

    /// Check every constraint (plus `extra`) and every driving dimension that involves an
    /// entity the plan changes. `value_override` replaces the stored value of one dimension
    /// (the one being driven).
    fn verify_plan(
        &self,
        plan: &EditPlan,
        extra: Option<&GeometricConstraint>,
        value_override: Option<(DimensionId, f64)>,
    ) -> Result<(), SketchError> {
        self.verify_plan_without(plan, extra, value_override, &[], &[])
    }

    /// [`Sketch::verify_plan`] for an edit that also removes the constraints at
    /// `dropped_constraints` (indices) and the dimensions `dropped_dimensions`, which are not
    /// checked.
    pub(crate) fn verify_plan_without(
        &self,
        plan: &EditPlan,
        extra: Option<&GeometricConstraint>,
        value_override: Option<(DimensionId, f64)>,
        dropped_constraints: &[usize],
        dropped_dimensions: &[DimensionId],
    ) -> Result<(), SketchError> {
        let touched: Vec<EntityId> = plan.ids().collect();
        let kept = self
            .constraints
            .iter()
            .enumerate()
            .filter(|(i, _)| !dropped_constraints.contains(i))
            .map(|(_, c)| c);
        for c in kept.chain(extra) {
            if c.entities().iter().any(|e| touched.contains(e))
                && self.constraint_holds(plan, c) == Some(false)
            {
                return Err(conflict());
            }
        }
        for d in &self.dimensions {
            if !d.is_driving()
                || dropped_dimensions.contains(&d.id())
                || !touched.iter().any(|e| d.kind().references(*e))
            {
                continue;
            }
            let wanted = match value_override {
                Some((id, v)) if id == d.id() => v,
                _ => d.value(),
            };
            if let Some(measured) = self.measure_dimension(plan, d.kind(), d.text_position())
                && (measured - wanted).abs() > SOLVE_TOL * wanted.abs().max(1.0)
            {
                return Err(conflict());
            }
        }
        Ok(())
    }

    /// Add a constraint, moving geometry to satisfy it first (module rules). A conflict
    /// with an existing constraint or driving dimension rejects it with code 3, changing
    /// nothing.
    pub(crate) fn add_solved_constraint(
        &mut self,
        c: GeometricConstraint,
    ) -> Result<GeometricConstraint, SketchError> {
        let holds = |plan: &EditPlan| self.is_met(plan, &c);
        // A kind that is not checked stays so; one that is has to come out met.
        let checked = holds(&EditPlan::default()).is_some();
        let meets = |plan: &EditPlan| holds(plan).unwrap_or(!checked);
        // The second entity moves; the first one does where the second is held.
        let solve = |moves: &GeometricConstraint| {
            let mut plan = EditPlan::default();
            if holds(&plan) != Some(true) {
                self.plan_satisfy(&mut plan, moves)?;
                self.reattach(&mut plan, None)?;
            }
            if !meets(&plan) {
                return Err(conflict());
            }
            self.verify_plan(&plan, Some(&c), None)?;
            Ok(plan)
        };
        // The curves that touched or mirrored each other go on doing so together with the
        // new constraint, or the other entity moves; when neither will do it is refused.
        let contacts = self.contacts();
        let (mut refused, mut recorded) = (None, None);
        // Either entity as a whole, then only what is free of both.
        let ways = std::iter::once(Some(c.clone()))
            .chain(c.exchanged().map(Some))
            .chain(std::iter::once(None));
        for moves in ways {
            let planned = match &moves {
                Some(moves) => solve(moves),
                None => self.plan_least_move(&c).and_then(|plan| {
                    self.verify_plan(&plan, Some(&c), None)?;
                    if !meets(&plan) {
                        return Err(conflict());
                    }
                    Ok(plan)
                }),
            };
            let moves = moves.unwrap_or_else(|| c.clone());
            let plan = match planned {
                Ok(plan) => plan,
                Err(e) => {
                    refused.get_or_insert(e);
                    continue;
                }
            };
            let mut solved = self.clone();
            solved.commit_plan(plan);
            solved.constraints.push(c.clone());
            let mut contacts = contacts.clone();
            contacts.extend(solved.contact(&c));
            let held = moves.entities().first().copied().unwrap_or_default();
            if solved.keep_contacts(&contacts, held) {
                self.restore(solved);
                return Ok(c);
            }
            refused.get_or_insert(conflict());
            recorded.get_or_insert(solved);
        }
        match recorded.filter(|_| self.replaying) {
            Some(solved) => {
                self.restore(solved);
                Ok(c)
            }
            None => Err(refused.unwrap_or_else(conflict)),
        }
    }

    /// Drive the dimension `id` to `value`: the second entity moves (module rules), the
    /// result is checked against the other constraints and driving dimensions, and only
    /// then are the geometry and the value stored. Kinds the crate cannot drive fail code 3
    /// (`dimension_not_drivable`).
    pub(crate) fn drive_dimension(
        &mut self,
        id: DimensionId,
        kind: &DimensionKind,
        value: f64,
    ) -> Result<(), SketchError> {
        self.drive_dimension_planned(id, kind, value).map_err(|e| {
            if e == conflict() {
                SketchError::InvalidGeometry("dimension_conflict")
            } else {
                e
            }
        })
    }

    fn drive_dimension_planned(
        &mut self,
        id: DimensionId,
        kind: &DimensionKind,
        value: f64,
    ) -> Result<(), SketchError> {
        let mut plan = EditPlan::default();
        let not_drivable = SketchError::InvalidGeometry("dimension_not_drivable");
        match kind {
            DimensionKind::Linear {
                entity_one,
                entity_two,
                orientation,
            } => {
                let p1 = self
                    .planned_point(&plan, *entity_one)
                    .ok_or(not_drivable.clone())?;
                let p2 = self
                    .planned_point(&plan, *entity_two)
                    .ok_or(not_drivable.clone())?;
                // A projected size of a spatial segment scales the whole
                // segment along its current direction.
                let delta = p2 - p1;
                let projected = match orientation {
                    DimensionOrientations::Horizontal => delta.x.abs(),
                    DimensionOrientations::Vertical => delta.y.abs(),
                    DimensionOrientations::Aligned => delta.length(),
                };
                let spatial_segment = !crate::entity::line_is_in_sketch_plane(p1, p2)
                    && self.iter().any(|e| {
                        matches!(e,SketchEntity::Curve(c)
                        if matches!(c.curve,CurveGeometry::Line(_))
                        && c.point_refs.contains(entity_one) && c.point_refs.contains(entity_two))
                    });
                let to = if spatial_segment && projected > SOLVE_TOL {
                    p1 + delta * (value / projected)
                } else {
                    match orientation {
                        DimensionOrientations::Aligned => {
                            let d = p2 - p1;
                            if d.length() <= SOLVE_TOL {
                                return Err(not_drivable);
                            }
                            p1 + d.normalized() * value
                        }
                        DimensionOrientations::Horizontal => {
                            let s = if p2.x < p1.x { -1.0 } else { 1.0 };
                            Point3::new(p1.x + s * value, p2.y, p2.z)
                        }
                        DimensionOrientations::Vertical => {
                            let s = if p2.y < p1.y { -1.0 } else { 1.0 };
                            Point3::new(p2.x, p1.y + s * value, p2.z)
                        }
                    }
                };
                // Keep a shared junction in place if the other end is
                // free to move. This also covers planar chains in a 3D sketch.
                let uses = |id| {
                    self.iter()
                        .filter(|e| matches!(e,SketchEntity::Curve(c) if c.point_refs.contains(id)))
                        .count()
                };
                let fixed = |id| self.entity_by_id(id).is_some_and(SketchEntity::is_fixed);
                if !fixed(*entity_one)
                    && (fixed(*entity_two)
                        || (uses(entity_one) == 1
                            && uses(entity_two) > 1
                            && self.solves_in_3d(None, &[])))
                {
                    self.plan_point(&mut plan, *entity_one, p1 + (p2 - to))?;
                } else {
                    self.plan_point(&mut plan, *entity_two, to)?;
                }
            }
            DimensionKind::Offset { line, entity_two }
            | DimensionKind::LinearDiameter { line, entity_two } => {
                let l = self.planned_line(&plan, *line).ok_or(conflict())?;
                let wanted = if matches!(kind, DimensionKind::LinearDiameter { .. }) {
                    value / 2.0
                } else {
                    value
                };
                // The offset lies on the shortest vector from the line to
                // the point or parallel line, including the out-of-plane component.
                let axis = l.direction().normalized();
                let shift_to_offset = |p: Point3| {
                    let v = p - l.start();
                    let normal = v - axis * v.dot(axis);
                    let distance = normal.length();
                    if distance > SOLVE_TOL {
                        normal * (wanted / distance - 1.)
                    } else if axis.cross(Vector3::Z).length() > SOLVE_TOL {
                        perp(axis) * wanted
                    } else {
                        Vector3::X * wanted
                    }
                };
                match plan.current(self, *entity_two).cloned() {
                    Some(SketchEntity::Point(p)) => {
                        self.plan_point(
                            &mut plan,
                            *entity_two,
                            p.point + shift_to_offset(p.point),
                        )?;
                    }
                    Some(SketchEntity::Curve(c)) => {
                        let CurveGeometry::Line(o) = c.curve else {
                            return Err(not_drivable);
                        };
                        // Driving the distance between two lines makes them parallel: the
                        // second line turns about its midpoint onto the first's direction,
                        // then moves across to the distance.
                        let turned = line_along(&o, aligned(l.direction().normalized(), &o));
                        let mid = turned.start() + turned.direction() * 0.5;
                        let shift = shift_to_offset(mid);
                        self.plan_reshape(
                            &mut plan,
                            *entity_two,
                            CurveGeometry::Line(SketchLine::new(
                                turned.start() + shift,
                                turned.end() + shift,
                            )),
                        )?;
                    }
                    _ => return Err(not_drivable),
                }
            }
            DimensionKind::Angular {
                line_one,
                line_two,
                supplementary,
            } => {
                // The angle between the directions that gives the sector's value.
                let value = if *supplementary {
                    std::f64::consts::PI - value
                } else {
                    value
                };
                let a = self.planned_line(&plan, *line_one).ok_or(conflict())?;
                let b = self.planned_line(&plan, *line_two).ok_or(conflict())?;
                let da = a.direction().normalized();
                let spatial = !crate::entity::line_is_in_sketch_plane(a.start(), a.end())
                    || !crate::entity::line_is_in_sketch_plane(b.start(), b.end());
                let across = if spatial {
                    spatial_perp(da, b.direction())
                } else if da.cross(b.direction()).z < 0. {
                    -perp(da)
                } else {
                    perp(da)
                };
                let dir = da * value.cos() + across * value.sin();
                let mut turned = line_along(&b, dir);
                if spatial {
                    let first = self.planned_curve(&plan, *line_one).ok_or(conflict())?;
                    let second = self.planned_curve(&plan, *line_two).ok_or(conflict())?;
                    let held = |id: &EntityId| {
                        first.point_refs.contains(id)
                            || self.entity_by_id(*id).is_some_and(SketchEntity::is_fixed)
                    };
                    let delta = dir * b.direction().length();
                    if second.point_refs.first().is_some_and(held) {
                        turned = SketchLine::new(b.start(), b.start() + delta);
                    } else if second.point_refs.get(1).is_some_and(held) {
                        turned = SketchLine::new(b.end() - delta, b.end());
                    }
                }
                self.plan_reshape(&mut plan, *line_two, CurveGeometry::Line(turned))?;
            }
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                supplementary,
            } => {
                let at = |id: &EntityId| self.planned_point(&plan, *id).ok_or(conflict());
                let (v, p, q) = (at(vertex)?, at(first)?, at(second)?);
                let wanted = if *supplementary {
                    std::f64::consts::PI - value
                } else {
                    value
                };
                let (ray, reach) = ((p - v).normalized(), q - v);
                let spatial = !crate::entity::line_is_in_sketch_plane(v, p)
                    || !crate::entity::line_is_in_sketch_plane(v, q);
                let across = if spatial {
                    spatial_perp(ray, reach)
                } else if ray.cross(reach).z < 0. {
                    -perp(ray)
                } else {
                    perp(ray)
                };
                let to = v + (ray * wanted.cos() + across * wanted.sin()) * reach.length();
                self.plan_point(&mut plan, *second, to)?;
            }
            DimensionKind::Diameter { entity } | DimensionKind::Radial { entity } => {
                let curve = self.planned_curve(&plan, *entity).ok_or(conflict())?;
                let r = radius_of(&curve.curve).ok_or(not_drivable.clone())?;
                let wanted = if matches!(kind, DimensionKind::Diameter { .. }) {
                    value / 2.0
                } else {
                    value
                };
                let centre = centre_of(&curve.curve).ok_or(conflict())?;
                let geometry =
                    transform_curve(&curve.curve, &scale_about_point(centre, wanted / r))?;
                self.plan_reshape(&mut plan, *entity, geometry)?;
            }
            DimensionKind::EllipseMajorRadius { ellipse }
            | DimensionKind::EllipseMinorRadius { ellipse } => {
                let curve = self.planned_curve(&plan, *ellipse).ok_or(conflict())?;
                let CurveGeometry::Ellipse(e) = &curve.curve else {
                    return Err(not_drivable);
                };
                let axis = curve.ellipse_major_axis().ok_or(conflict())?;
                let (mut major, mut minor) = curve.ellipse_radii().ok_or(conflict())?;
                if matches!(kind, DimensionKind::EllipseMajorRadius { .. }) {
                    major = value;
                } else {
                    minor = value;
                }
                let swapped = minor > major;
                let (stored_axis, a, b) = if swapped {
                    (e.normal().cross(axis).normalized(), minor, major)
                } else {
                    (axis, major, minor)
                };
                let rebuilt = Ellipse3D::create_proper(e.center(), e.normal(), stored_axis, a, b)
                    .map_err(|_| SketchError::InvalidArgument("dimensionValue"))?;
                self.plan_reshape(&mut plan, *ellipse, CurveGeometry::Ellipse(rebuilt))?;
                if let Some(SketchEntity::Curve(c)) = plan.planned(*ellipse).cloned() {
                    let mut c = c;
                    c.ellipse_axes_swapped = swapped;
                    plan.set(SketchEntity::Curve(c));
                }
            }
            DimensionKind::ConcentricCircle {
                circle_one,
                circle_two,
            } => {
                let r1 = radius_of(
                    &self
                        .planned_curve(&plan, *circle_one)
                        .ok_or(conflict())?
                        .curve,
                )
                .ok_or(not_drivable.clone())?;
                let two = self.planned_curve(&plan, *circle_two).ok_or(conflict())?;
                let r2 = radius_of(&two.curve).ok_or(not_drivable.clone())?;
                let side = if r2 < r1 { -1.0 } else { 1.0 };
                let wanted = r1 + side * value;
                if wanted <= 0.0 {
                    return Err(SketchError::InvalidArgument("dimensionValue"));
                }
                let centre = centre_of(&two.curve).ok_or(conflict())?;
                let geometry =
                    transform_curve(&two.curve, &scale_about_point(centre, wanted / r2))?;
                self.plan_reshape(&mut plan, *circle_two, geometry)?;
            }
            DimensionKind::TangentDistance { .. } | DimensionKind::OffsetCurves { .. } => {
                return Err(not_drivable);
            }
        }
        self.reattach(&mut plan, None)?;
        let text = self
            .dimension_by_id(id)
            .map_or(Point3::ORIGIN, |d| d.text_position());
        if let Some(measured) = self.measure_dimension(&plan, kind, text)
            && (measured - value).abs() > SOLVE_TOL * value.abs().max(1.0)
        {
            return Err(conflict());
        }
        self.verify_plan(&plan, None, Some((id, value)))?;
        self.commit_plan(plan);
        Ok(())
    }
}
