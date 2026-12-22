//! Coordinated geometry edits. A sketch point can be shared by several curves (§2.3 point
//! sharing), so an edit that moves a point must keep every curve that uses it attached. The
//! edits here are planned in full against the current sketch and committed together: a
//! failure anywhere in the plan leaves the sketch untouched.
//!
//! Reattachment rules for a curve that shares a moved point but is not itself edited:
//! - a curve whose every defining point moves under the edit's transform is carried by it;
//! - a line is stretched: the endpoint nearer the moved point's old position takes the new
//!   position;
//! - any other curve kind cannot be reshaped from one moved point here, and a fixed curve
//!   or a fixed point must not move: both reject the edit (code 3).

use std::collections::BTreeMap;

use cw_geom::Arc3D;
use cw_math::{Matrix4, Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::entity::{
    CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine, TextKind,
};
use crate::error::SketchError;
use crate::sketch::{Sketch, all_finite, transform_curve, transform_entity};
use crate::solve::features;
use crate::trim::nearest_on_carrier;

/// The tolerance within which a sketch point sits on a curve's defining point or carrier.
const REF_TOL: f64 = 1e-6;

/// The tolerance of the drag's hold checks.
const HOLD_TOL: f64 = 1e-9;

/// True for the curve kinds whose first defining point is a centre.
fn has_centre(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Arc | CurveKind::Circle | CurveKind::Ellipse | CurveKind::EllipticalArc
    )
}

/// The turn about `centre` that carries the sketch origin nearest to its position shifted by
/// `shift` (no turn when the origin is the centre).
fn turn_about(centre: Point3, shift: Vector3) -> Matrix4 {
    let a = Point3::ORIGIN - centre;
    let b = a + shift;
    if a.length() <= HOLD_TOL {
        return Matrix4::IDENTITY;
    }
    let angle = a.cross(b).z.atan2(a.dot(b));
    Matrix4::rotation(angle, Vector3::Z, centre)
}

/// What a drag's held geometry demands of the rigid motion.
#[derive(Clone, Copy, Debug)]
enum Hold {
    /// A fixed point of the set stays.
    Point(Point3),
    /// A fixed line of the set stays on its carrier.
    Carrier(SketchLine),
    /// A fixed point stays on a dragged line's carrier.
    OnLine(Point3, SketchLine),
    /// A fixed point stays on a dragged circle (centre, radius).
    OnCircle(Point3, Point3, f64),
    /// Nothing may move.
    Locked,
}

impl Hold {
    fn allows(&self, m: &Matrix4) -> bool {
        match *self {
            Hold::Point(p) => m.transform_point(p).distance_to(p) <= HOLD_TOL,
            Hold::Carrier(l) => {
                let d = l.direction().normalized();
                let moved_d = m.transform_vector(d);
                let off = m.transform_point(l.start()) - l.start();
                moved_d.cross(d).length() <= HOLD_TOL && off.cross(d).length() <= HOLD_TOL
            }
            Hold::OnLine(q, l) => {
                let a = m.transform_point(l.start());
                let d = m.transform_vector(l.direction()).normalized();
                (q - a).cross(d).length() <= HOLD_TOL
            }
            Hold::OnCircle(q, c, r) => (q.distance_to(m.transform_point(c)) - r).abs() <= HOLD_TOL,
            Hold::Locked => {
                m.m.iter()
                    .flatten()
                    .zip(Matrix4::IDENTITY.m.iter().flatten())
                    .all(|(a, b)| (a - b).abs() <= HOLD_TOL)
            }
        }
    }
}

/// Where the carriers of `moved` and `fixed` (lines or circles) meet, nearest `near`.
fn crossing_nearest(moved: &CurveGeometry, fixed: &CurveGeometry, near: Point3) -> Option<Point3> {
    let circle = |g: &CurveGeometry| match g {
        CurveGeometry::Arc(a) => Some((a.center(), a.radius())),
        CurveGeometry::Circle(c) => Some((c.center(), c.radius())),
        _ => None,
    };
    let candidates: Vec<Point3> = match (moved, fixed) {
        (CurveGeometry::Line(a), CurveGeometry::Line(b)) => {
            let (da, db) = (a.direction(), b.direction());
            let den = da.cross(db).z;
            if den.abs() <= 1e-15 {
                return None;
            }
            let t = (b.start() - a.start()).cross(db).z / den;
            vec![a.start() + da * t]
        }
        (CurveGeometry::Line(l), other) | (other, CurveGeometry::Line(l)) => {
            let (c, r) = circle(other)?;
            let d = l.direction().normalized();
            let foot = l.start() + d * (c - l.start()).dot(d);
            let h2 = r * r - foot.distance_to(c).powi(2);
            if h2 < 0.0 {
                return None;
            }
            vec![foot + d * h2.sqrt(), foot - d * h2.sqrt()]
        }
        (a, b) => {
            let ((c1, r1), (c2, r2)) = (circle(a)?, circle(b)?);
            let v = c2 - c1;
            let d = v.length();
            if !(d > 0.0) || d > r1 + r2 || d < (r1 - r2).abs() {
                return None;
            }
            let u = v * (1.0 / d);
            let along = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
            let across = (r1 * r1 - along * along).max(0.0).sqrt();
            let n = Vector3::Z.cross(u);
            vec![c1 + u * along + n * across, c1 + u * along - n * across]
        }
    };
    candidates
        .into_iter()
        .min_by(|a, b| a.distance_to(near).total_cmp(&b.distance_to(near)))
}

/// Planned entity replacements keyed by id, plus the old and new position of every sketch
/// point the plan moves.
#[derive(Debug, Default)]
pub(crate) struct EditPlan {
    entities: BTreeMap<EntityId, SketchEntity>,
    moved_points: BTreeMap<EntityId, (Point3, Point3)>,
}

impl EditPlan {
    /// Plan `entity` as the replacement of the entity with the same id.
    pub(crate) fn set(&mut self, entity: SketchEntity) {
        self.entities.insert(entity.id(), entity);
    }

    /// The planned replacement of `id`, if any.
    pub(crate) fn planned(&self, id: EntityId) -> Option<&SketchEntity> {
        self.entities.get(&id)
    }

    /// The entity `id` as the plan leaves it: the planned replacement, or the sketch's
    /// current entity.
    pub(crate) fn current<'a>(
        &'a self,
        sketch: &'a Sketch,
        id: EntityId,
    ) -> Option<&'a SketchEntity> {
        self.entities.get(&id).or_else(|| sketch.entity_by_id(id))
    }

    /// The ids the plan replaces.
    pub(crate) fn ids(&self) -> impl Iterator<Item = EntityId> + '_ {
        self.entities.keys().copied()
    }

    /// Plan the sketch point `id` at `to`. A fixed point refuses to move.
    pub(crate) fn move_point(
        &mut self,
        sketch: &Sketch,
        id: EntityId,
        to: Point3,
    ) -> Result<(), SketchError> {
        let Some(SketchEntity::Point(p)) = sketch.entity_by_id(id) else {
            return Ok(());
        };
        if !all_finite(to) {
            return Err(SketchError::EditInput("degenerate_transform"));
        }
        if p.is_fixed && p.point.distance_to(to) > 0.0 {
            return Err(SketchError::EditInput("blocked_by_fixed"));
        }
        let mut moved = p.clone();
        moved.point = to;
        self.moved_points.insert(id, (p.point, to));
        self.set(SketchEntity::Point(moved));
        Ok(())
    }

    /// True when the plan moves the sketch point `id`.
    pub(crate) fn moves_point(&self, id: EntityId) -> bool {
        self.moved_points.contains_key(&id)
    }
}

impl Sketch {
    /// The curve `id` as the plan leaves it.
    fn curve_now(&self, plan: &EditPlan, id: EntityId) -> Option<SketchCurve> {
        match plan.current(self, id) {
            Some(SketchEntity::Curve(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// The point `id` as the plan leaves it.
    fn point_now(&self, plan: &EditPlan, id: EntityId) -> Option<Point3> {
        match plan.current(self, id) {
            Some(SketchEntity::Point(p)) => Some(p.point),
            _ => None,
        }
    }

    /// Plan the point `id` at `to`, whatever its flags (the caller decides what is held).
    fn place_point(
        &self,
        plan: &mut EditPlan,
        id: EntityId,
        to: Point3,
    ) -> Result<(), SketchError> {
        let Some(SketchEntity::Point(p)) = self.entity_by_id(id) else {
            return Ok(());
        };
        if !all_finite(to) {
            return Err(SketchError::EditInput("degenerate_transform"));
        }
        let mut moved = p.clone();
        moved.point = to;
        plan.moved_points.insert(id, (p.point, to));
        plan.set(SketchEntity::Point(moved));
        Ok(())
    }

    /// The curves other than those in `except` that use the point `id`.
    fn users_of(&self, id: EntityId, except: &[EntityId]) -> Vec<&SketchCurve> {
        self.iter()
            .filter_map(|e| match e {
                SketchEntity::Curve(c) if !except.contains(&c.id) && c.point_refs.contains(&id) => {
                    Some(c)
                }
                _ => None,
            })
            .collect()
    }

    /// Rebuild the planned curve `id` from the planned positions of its points: a line
    /// between its ends; an arc about its centre with the radius from centre to start and
    /// the sweep from start to end; a circle, ellipse or elliptical arc recentred keeping its
    /// shape (an elliptical arc takes its ends' parameters); a spline or conic through its
    /// points.
    fn refit(&self, plan: &mut EditPlan, id: EntityId) -> Result<(), SketchError> {
        let Some(original) = self.entity_by_id(id).and_then(|e| match e {
            SketchEntity::Curve(c) => Some(c.clone()),
            _ => None,
        }) else {
            return Ok(());
        };
        let Some(mut curve) = self.curve_now(plan, id) else {
            return Ok(());
        };
        // Each point's planned position at the defining point it sat on originally; the
        // other defining points stay where the plan has them.
        let old = features(&original.curve);
        let base = features(&curve.curve);
        if base.len() != old.len() {
            return Ok(());
        }
        let mut now = base.clone();
        for r in &original.point_refs {
            let (Some(SketchEntity::Point(p)), Some(q)) =
                (self.entity_by_id(*r), self.point_now(plan, *r))
            else {
                continue;
            };
            if let Some((i, _)) = old
                .iter()
                .enumerate()
                .map(|(i, f)| (i, f.distance_to(p.point)))
                .filter(|(_, d)| *d <= REF_TOL)
                .min_by(|x, y| x.1.total_cmp(&y.1))
            {
                now[i] = q;
            }
        }
        curve.curve = match &curve.curve {
            CurveGeometry::Line(_) => CurveGeometry::Line(SketchLine::new(now[0], now[1])),
            CurveGeometry::Arc(a) => {
                // Centre moved: the radius from centre to start and the sweep from start to
                // end; the ends otherwise land on the circle as they are.
                let radius = now[0].distance_to(now[1]);
                let x = a.reference_vector();
                let y = a.normal().cross(x);
                let angle = |p: Point3| {
                    let v = p - now[0];
                    v.dot(y).atan2(v.dot(x))
                };
                let start = angle(now[1]);
                let sweep = (angle(now[2]) - start).rem_euclid(std::f64::consts::TAU);
                let sweep = if sweep <= 0.0 { a.sweep() } else { sweep };
                CurveGeometry::Arc(
                    Arc3D::create_by_center(now[0], a.normal(), x, radius, start, start + sweep)
                        .map_err(|_| SketchError::EditInput("degenerate_transform"))?,
                )
            }
            CurveGeometry::Circle(c) => {
                let mut c = *c;
                c.set_center(now[0])
                    .map_err(|_| SketchError::EditInput("degenerate_transform"))?;
                CurveGeometry::Circle(c)
            }
            CurveGeometry::Ellipse(_) | CurveGeometry::EllipticalArc(_) => {
                let shift = now[0] - base[0];
                let moved = transform_curve(&curve.curve, &Matrix4::from_translation(shift))?;
                match moved {
                    CurveGeometry::EllipticalArc(e) => {
                        let m = e.major_axis();
                        let minor = e.normal().cross(m);
                        let param = |p: Point3| {
                            let v = p - e.center();
                            (v.dot(minor) / e.minor_radius()).atan2(v.dot(m) / e.major_radius())
                        };
                        let start = param(now[1]);
                        let sweep = (param(now[2]) - start).rem_euclid(std::f64::consts::TAU);
                        let sweep = if sweep <= 0.0 { e.sweep() } else { sweep };
                        CurveGeometry::EllipticalArc(
                            cw_geom::EllipticalArc3D::create(
                                e.center(),
                                e.normal(),
                                m,
                                e.major_radius(),
                                e.minor_radius(),
                                start,
                                start + sweep,
                            )
                            .map_err(|_| SketchError::EditInput("degenerate_transform"))?,
                        )
                    }
                    other => other,
                }
            }
            // A fitted spline is refit from scratch through its moved points under its
            // conditions.
            CurveGeometry::FittedSpline {
                degree, conditions, ..
            } => CurveGeometry::FittedSpline {
                degree: *degree,
                fit_points: now,
                conditions: conditions.clone(),
                curve: None,
            },
            CurveGeometry::ControlPointSpline { degree, knots, .. } => {
                CurveGeometry::ControlPointSpline {
                    degree: *degree,
                    control_points: now,
                    knots: knots.clone(),
                }
            }
            CurveGeometry::Conic { rho, .. } => CurveGeometry::Conic {
                nurbs: crate::sketch::conic_nurbs(now[0], now[1], now[2], *rho)
                    .map_err(|_| SketchError::EditInput("degenerate_transform"))?,
                rho: *rho,
                control_points: now,
            },
            other => other.clone(),
        };
        plan.set(SketchEntity::Curve(curve));
        Ok(())
    }

    /// Plan a rotation or scale `m` of the entities `ids` (`Sketch::move` with a transform
    /// that does more than translate, and `Sketch::scale`):
    /// 1. the moved points are the selected points, the selected curves' points and the
    ///    points tied to them by point–point coincident constraints;
    /// 2. a fixed or projected point stays, as do all the points of a fixed or projected
    ///    curve that uses one of them;
    /// 3. a selected open arc touching a held point through an end stays with its centre and
    ///    other end, and so does a selected arc joined end to end to such an arc;
    /// 4. every other moved point and selected curve is transformed — a selected line is
    ///    refit between its points, so one with a held end turns and stretches about it;
    /// 5. an unselected curve sharing a moved point follows: an open arc touching it through
    ///    an end, and a control-point spline with its frame shown, move rigidly with all their
    ///    points; an arc or circle touched at its centre is recentred (a circle keeps its
    ///    radius, an arc takes its radius from centre to start and its sweep from start to
    ///    end); an ellipse or elliptical arc is recentred keeping its axes and radii; a line
    ///    is refit to its end points; a fitted spline is refit through its fit points last.
    /// Multi-line text does not move; legacy text takes the transform.
    pub(crate) fn plan_transform(
        &self,
        ids: &[EntityId],
        m: &Matrix4,
    ) -> Result<EditPlan, SketchError> {
        let mut plan = EditPlan::default();
        let selected_curves: Vec<EntityId> = ids
            .iter()
            .copied()
            .filter(|id| matches!(self.entity_by_id(*id), Some(SketchEntity::Curve(_))))
            .collect();
        // 1. The points to move.
        let mut points: Vec<EntityId> = Vec::new();
        for id in ids {
            match self.entity_by_id(*id) {
                Some(SketchEntity::Point(_)) => points.push(*id),
                Some(SketchEntity::Curve(c)) => points.extend(c.point_refs.iter().copied()),
                _ => {}
            }
        }
        loop {
            let before = points.len();
            for c in &self.constraints {
                if let GeometricConstraint::Coincident { first, second } = c
                    && matches!(self.entity_by_id(*second), Some(SketchEntity::Point(_)))
                {
                    for (a, b) in [(*first, *second), (*second, *first)] {
                        if points.contains(&a) && !points.contains(&b) {
                            points.push(b);
                        }
                    }
                }
            }
            if points.len() == before {
                break;
            }
        }
        // 2. The held points.
        let mut held: Vec<EntityId> = Vec::new();
        for p in &points {
            if let Some(SketchEntity::Point(q)) = self.entity_by_id(*p)
                && (q.is_fixed || q.is_projected)
            {
                held.push(*p);
            }
            for user in self.users_of(*p, &[]) {
                if user.is_fixed || user.is_projected {
                    held.extend(user.point_refs.iter().copied());
                }
            }
        }
        // 3. Selected open arcs touching a held point through an end, chained end to end.
        let mut excluded: Vec<EntityId> = Vec::new();
        loop {
            let before = excluded.len();
            for id in &selected_curves {
                let Some(SketchEntity::Curve(c)) = self.entity_by_id(*id) else {
                    continue;
                };
                if c.kind != CurveKind::Arc || excluded.contains(id) {
                    continue;
                }
                let ends = &c.point_refs[c.point_refs.len().min(1)..];
                let touches = ends.iter().any(|r| {
                    held.contains(r)
                        || excluded.iter().any(|x| {
                            matches!(self.entity_by_id(*x), Some(SketchEntity::Curve(o))
                                if o.point_refs[o.point_refs.len().min(1)..].contains(r))
                        })
                });
                if touches {
                    excluded.push(*id);
                    held.extend(c.point_refs.iter().copied());
                }
            }
            if excluded.len() == before {
                break;
            }
        }
        // 4. Transform the moved points and the selected curves.
        for p in &points {
            if held.contains(p) || plan.moves_point(*p) {
                continue;
            }
            if let Some(q) = self.point_now(&plan, *p) {
                self.place_point(&mut plan, *p, m.transform_point(q))?;
            }
        }
        for id in ids {
            match self.entity_by_id(*id) {
                Some(SketchEntity::Curve(c)) if !excluded.contains(id) => {
                    if c.kind == CurveKind::Line {
                        self.refit(&mut plan, *id)?;
                    } else {
                        plan.set(transform_entity(&SketchEntity::Curve(c.clone()), m)?);
                    }
                }
                Some(t @ SketchEntity::Text(text)) if text.kind == TextKind::LegacyText => {
                    plan.set(transform_entity(t, m)?);
                }
                _ => {}
            }
        }
        // 5. The unselected curves sharing a moved point.
        let moved: Vec<EntityId> = plan.moved_points.keys().copied().collect();
        let mut splines_last: Vec<EntityId> = Vec::new();
        for e in self.iter() {
            let SketchEntity::Curve(c) = e else { continue };
            if ids.contains(&c.id) || !c.point_refs.iter().any(|r| moved.contains(r)) {
                continue;
            }
            let centre_only = has_centre(c.kind)
                && moved.contains(&c.point_refs[0])
                && !c.point_refs[1..].iter().any(|r| moved.contains(r));
            match c.kind {
                CurveKind::Arc if !centre_only => {
                    plan.set(transform_entity(e, m)?);
                    for r in &c.point_refs {
                        if !plan.moves_point(*r)
                            && let Some(q) = self.point_now(&plan, *r)
                        {
                            self.place_point(&mut plan, *r, m.transform_point(q))?;
                        }
                    }
                }
                CurveKind::ControlPointSpline if c.is_frame_displayed => {
                    plan.set(transform_entity(e, m)?);
                    for r in c.point_refs.iter().chain(&c.helper_lines) {
                        if let Some(SketchEntity::Curve(line)) = self.entity_by_id(*r) {
                            plan.set(transform_entity(&SketchEntity::Curve(line.clone()), m)?);
                        } else if !plan.moves_point(*r)
                            && let Some(q) = self.point_now(&plan, *r)
                        {
                            self.place_point(&mut plan, *r, m.transform_point(q))?;
                        }
                    }
                }
                CurveKind::FittedSpline => splines_last.push(c.id),
                _ => self.refit(&mut plan, c.id)?,
            }
        }
        for id in splines_last {
            self.refit(&mut plan, id)?;
        }
        Ok(plan)
    }

    /// Plan a drag of `ids` by the translation `m` (`Sketch::move` with a pure translation).
    /// `None` when the drag is blocked and nothing moves.
    ///
    /// The dragged set — the selected points and curves, each curve's centre and the end
    /// points no unselected curve uses, and the entities tied to them by coincident,
    /// midpoint and concentric constraints — moves as one rigid body. Of the motions the
    /// held geometry leaves it, it takes the one that carries the sketch origin nearest to
    /// its translated position: the full translation when nothing holds it; a slide along a
    /// fixed line in the set (or along a dragged line through a fixed point it shares); a
    /// turn about a fixed point or the centre of a fixed arc or circle in the set (or about a
    /// fixed point a dragged curve shares); none with a fixed ellipse or spline in the set.
    ///
    /// A point a dragged curve shares with an unselected curve moves the least it can to stay
    /// on the dragged curve: a fixed point stays, a point on a fixed line or circle slides
    /// to where the two meet, any other point goes to its nearest point on the dragged curve.
    /// The dragged curve is refit to its points, and so are the unselected curves using a
    /// moved point (a line stretches; any other curve must still pass through it, otherwise
    /// the drag is blocked).
    pub(crate) fn plan_drag(
        &self,
        ids: &[EntityId],
        m: &Matrix4,
    ) -> Result<Option<EditPlan>, SketchError> {
        let shift = m.transform_point(Point3::ORIGIN) - Point3::ORIGIN;
        // The selection and the entities tied to it.
        let mut selection: Vec<EntityId> = ids.to_vec();
        loop {
            let before = selection.len();
            for c in &self.constraints {
                let pair = match c {
                    GeometricConstraint::Coincident { first, second }
                    | GeometricConstraint::Concentric { first, second } => (*first, *second),
                    GeometricConstraint::MidPoint { line, point } => (*line, *point),
                    _ => continue,
                };
                for (a, b) in [pair, (pair.1, pair.0)] {
                    if selection.contains(&a) && !selection.contains(&b) {
                        selection.push(b);
                    }
                }
            }
            if selection.len() == before {
                break;
            }
        }
        let curves: Vec<SketchCurve> = selection
            .iter()
            .filter_map(|id| match self.entity_by_id(*id) {
                Some(SketchEntity::Curve(c)) => Some(c.clone()),
                _ => None,
            })
            .collect();
        let curve_ids: Vec<EntityId> = curves.iter().map(|c| c.id).collect();
        // The rigid set's points and the shared points.
        let mut set_points: Vec<EntityId> = selection
            .iter()
            .copied()
            .filter(|id| matches!(self.entity_by_id(*id), Some(SketchEntity::Point(_))))
            .collect();
        let mut shared: Vec<(EntityId, Vec<EntityId>)> = Vec::new();
        for c in &curves {
            for (i, r) in c.point_refs.iter().enumerate() {
                let centre = i == 0 && has_centre(c.kind);
                if centre || self.users_of(*r, &curve_ids).is_empty() {
                    if !set_points.contains(r) {
                        set_points.push(*r);
                    }
                } else if !set_points.contains(r) {
                    match shared.iter_mut().find(|(p, _)| p == r) {
                        Some((_, users)) => users.push(c.id),
                        None => shared.push((*r, vec![c.id])),
                    }
                }
            }
        }
        shared.retain(|(p, _)| !set_points.contains(p));
        // The holds on the rigid motion and the candidate motions they leave.
        let mut candidates: Vec<Matrix4> = Vec::new();
        let mut checks: Vec<Hold> = Vec::new();
        for p in &set_points {
            if let Some(SketchEntity::Point(q)) = self.entity_by_id(*p)
                && q.is_fixed
            {
                candidates.push(turn_about(q.point, shift));
                checks.push(Hold::Point(q.point));
            }
        }
        for c in &curves {
            if !c.is_fixed {
                continue;
            }
            match &c.curve {
                CurveGeometry::Line(l) => {
                    let d = l.direction().normalized();
                    candidates.push(Matrix4::from_translation(d * shift.dot(d)));
                    checks.push(Hold::Carrier(*l));
                }
                CurveGeometry::Arc(a) => {
                    candidates.push(turn_about(a.center(), shift));
                    checks.push(Hold::Point(a.center()));
                }
                CurveGeometry::Circle(k) => {
                    candidates.push(turn_about(k.center(), shift));
                    checks.push(Hold::Point(k.center()));
                }
                _ => checks.push(Hold::Locked),
            }
        }
        for (p, users) in &shared {
            let Some(SketchEntity::Point(q)) = self.entity_by_id(*p) else {
                continue;
            };
            if !q.is_fixed {
                continue;
            }
            for u in users {
                let Some(c) = curves.iter().find(|c| c.id == *u) else {
                    continue;
                };
                candidates.push(turn_about(q.point, shift));
                match &c.curve {
                    CurveGeometry::Line(l) => {
                        let d = l.direction().normalized();
                        candidates.push(Matrix4::from_translation(d * shift.dot(d)));
                        checks.push(Hold::OnLine(q.point, *l));
                    }
                    CurveGeometry::Arc(a) => {
                        candidates.push(turn_about(a.center(), shift));
                        checks.push(Hold::OnCircle(q.point, a.center(), a.radius()));
                    }
                    CurveGeometry::Circle(k) => {
                        candidates.push(turn_about(k.center(), shift));
                        checks.push(Hold::OnCircle(q.point, k.center(), k.radius()));
                    }
                    _ => checks.push(Hold::Locked),
                }
            }
        }
        let motion = if checks.is_empty() {
            *m
        } else {
            candidates.push(Matrix4::IDENTITY);
            let target = Point3::ORIGIN + shift;
            candidates
                .into_iter()
                .filter(|c| checks.iter().all(|h| h.allows(c)))
                .min_by(|a, b| {
                    a.transform_point(Point3::ORIGIN)
                        .distance_to(target)
                        .total_cmp(&b.transform_point(Point3::ORIGIN).distance_to(target))
                })
                .unwrap_or(Matrix4::IDENTITY)
        };
        // Move the rigid set.
        let mut plan = EditPlan::default();
        for p in &set_points {
            if let Some(q) = self.point_now(&plan, *p) {
                let to = motion.transform_point(q);
                if to.distance_to(q) > 0.0 {
                    self.place_point(&mut plan, *p, to)?;
                }
            }
        }
        for c in &curves {
            plan.set(transform_entity(&SketchEntity::Curve(c.clone()), &motion)?);
        }
        for id in &selection {
            if let Some(t @ SketchEntity::Text(_)) = self.entity_by_id(*id) {
                plan.set(transform_entity(t, &motion)?);
            }
        }
        // The shared points: the least move that keeps them on the dragged curves.
        for (p, users) in &shared {
            let Some(SketchEntity::Point(q)) = self.entity_by_id(*p) else {
                continue;
            };
            if q.is_fixed {
                continue;
            }
            let moved: Vec<CurveGeometry> = users
                .iter()
                .filter_map(|u| self.curve_now(&plan, *u).map(|c| c.curve))
                .collect();
            let fixed: Vec<CurveGeometry> = self
                .users_of(*p, &curve_ids)
                .into_iter()
                .filter(|c| c.is_fixed)
                .map(|c| c.curve.clone())
                .collect();
            let to = if moved.len() > 1 {
                motion.transform_point(q.point)
            } else if let Some(f) = fixed.first() {
                match crossing_nearest(&moved[0], f, q.point) {
                    Some(x) => x,
                    None => return Ok(None),
                }
            } else {
                match nearest_on_carrier(&moved[0], q.point) {
                    Some(x) => x,
                    None => return Ok(None),
                }
            };
            if to.distance_to(q.point) > 0.0 {
                self.place_point(&mut plan, *p, to)?;
            }
        }
        // Refit the dragged curves with shared ends, and the unselected curves using a
        // moved point.
        for (_, users) in &shared {
            for u in users {
                self.refit(&mut plan, *u)?;
            }
        }
        let moved: Vec<EntityId> = plan.moved_points.keys().copied().collect();
        for e in self.iter() {
            let SketchEntity::Curve(c) = e else { continue };
            if curve_ids.contains(&c.id) || !c.point_refs.iter().any(|r| moved.contains(r)) {
                continue;
            }
            if c.kind == CurveKind::Line {
                self.refit(&mut plan, c.id)?;
            } else if c.point_refs.iter().filter(|r| moved.contains(r)).any(|r| {
                self.point_now(&plan, *r).is_some_and(|q| {
                    nearest_on_carrier(&c.curve, q).is_none_or(|n| n.distance_to(q) > REF_TOL)
                })
            }) {
                return Ok(None);
            } else {
                self.refit(&mut plan, c.id)?;
            }
        }
        Ok(Some(plan))
    }

    /// Commit every planned replacement; path text then takes the new plane of its path.    /// Reattach every curve that shares a point the plan moves and is not itself planned
    /// (module rules). `carried` is the edit's transform, when it has one: a curve whose
    /// every defining point moves is carried by it.
    pub(crate) fn reattach(
        &self,
        plan: &mut EditPlan,
        carried: Option<&Matrix4>,
    ) -> Result<(), SketchError> {
        self.propagate_coincident(plan)?;
        let mut replacements = Vec::new();
        for entity in self.iter() {
            let SketchEntity::Curve(c) = entity else {
                continue;
            };
            if plan.planned(c.id).is_some() {
                continue;
            }
            let hits: Vec<EntityId> = c
                .point_refs
                .iter()
                .copied()
                .filter(|r| plan.moves_point(*r))
                .collect();
            if hits.is_empty() {
                continue;
            }
            if c.is_fixed {
                return Err(SketchError::EditInput("blocked_by_fixed"));
            }
            if let Some(m) = carried
                && c.point_refs.iter().all(|r| plan.moves_point(*r))
            {
                replacements.push(transform_entity(entity, m)?);
                continue;
            }
            let CurveGeometry::Line(line) = &c.curve else {
                return Err(SketchError::EditInput("attached_curve_conflict"));
            };
            let (mut start, mut end) = (line.start(), line.end());
            for r in hits {
                let (old, new) = plan.moved_points[&r];
                if old.distance_to(line.start()) <= old.distance_to(line.end()) {
                    start = new;
                } else {
                    end = new;
                }
            }
            let mut stretched = c.clone();
            stretched.curve = CurveGeometry::Line(SketchLine::new(start, end));
            replacements.push(SketchEntity::Curve(stretched));
        }
        for r in replacements {
            plan.set(r);
        }
        Ok(())
    }

    /// Commit every planned replacement; path text then takes the new plane of its path.
    pub(crate) fn commit_plan(&mut self, plan: EditPlan) {
        for (id, entity) in plan.entities {
            if let Some(index) = self.entity_index(id) {
                self.entities[index] = entity;
            }
        }
        self.refresh_path_text_planes();
    }
}
