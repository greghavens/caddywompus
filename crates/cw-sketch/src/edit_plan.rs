//! Coordinated geometry edits. A sketch point can be shared by several curves (§2.3 point
//! sharing), so an edit that moves a point must keep every curve that uses it attached. The
//! edits here are planned in full against the current sketch and committed together: a
//! failure anywhere in the plan leaves the sketch untouched.
//!
//! Reattachment rules for a curve that shares a moved point but is not itself edited:
//! - a curve whose every defining point moves under the edit's transform is carried by it;
//! - a line is stretched: the endpoint nearer the moved point's old position takes the new
//!   position;
//! - an arc sharing one moved end keeps its centre, takes the moved end's distance as its
//!   radius, and moves its other end out along its own radius line;
//! - any other curve kind cannot be reshaped from one moved point here, and a fixed curve
//!   or a fixed point must not move: both reject the edit (code 3).

use std::collections::BTreeMap;

use cw_geom::Arc3D;
use cw_math::{Matrix4, Point3};

use crate::constraints::GeometricConstraint;
use crate::entity::{
    CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine, TextKind,
};
use crate::error::SketchError;
use crate::sketch::{Sketch, all_finite, transform_curve, transform_entity};
use crate::solve::features;

/// The tolerance within which a sketch point sits on a curve's defining point or carrier.
const REF_TOL: f64 = 1e-6;

/// True for the curve kinds whose first defining point is a centre.
fn has_centre(kind: CurveKind) -> bool {
    matches!(
        kind,
        CurveKind::Arc | CurveKind::Circle | CurveKind::Ellipse | CurveKind::EllipticalArc
    )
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
                    Arc3D::create_proper(now[0], a.normal(), x, radius, start, start + sweep)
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
                            cw_geom::EllipticalArc3D::create_proper(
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
                nurbs: crate::sketch::conic_nurbs(now[0], now[1], now[2], *rho),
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
    ///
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

    /// Plan a drag of `ids` by the translation `m`. The selection first takes in the
    /// unselected entities tied to it by coincident, midpoint and concentric constraints, so
    /// they follow. A point that is fixed or belongs to a fixed curve holds still: a selected
    /// line with one end held stretches from that end, any other selected curve with a held
    /// point (and a fixed curve) stays where it is. The curves sharing a moved point are
    /// reattached (module rules).
    pub(crate) fn plan_drag(&self, ids: &[EntityId], m: &Matrix4) -> Result<EditPlan, SketchError> {
        let mut held: Vec<EntityId> = Vec::new();
        for e in self.iter() {
            match e {
                SketchEntity::Point(p) if p.is_fixed => held.push(p.id),
                SketchEntity::Curve(c) if c.is_fixed => held.extend(c.point_refs.iter().copied()),
                _ => {}
            }
        }
        let movable = |id: EntityId| match self.entity_by_id(id) {
            Some(SketchEntity::Point(_)) => !held.contains(&id),
            Some(SketchEntity::Curve(c)) => !c.is_fixed,
            _ => false,
        };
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
                    if selection.contains(&a) && !selection.contains(&b) && movable(b) {
                        selection.push(b);
                    }
                }
            }
            if selection.len() == before {
                break;
            }
        }
        let mut plan = EditPlan::default();
        for id in &selection {
            let Some(entity) = self.entity_by_id(*id) else {
                continue;
            };
            if plan.planned(*id).is_some() {
                continue;
            }
            match entity {
                SketchEntity::Point(p) => {
                    if !held.contains(id) {
                        plan.move_point(self, *id, m.transform_point(p.point))?;
                    }
                }
                SketchEntity::Curve(c) => {
                    if c.is_fixed {
                        continue;
                    }
                    let any_held = c.point_refs.iter().any(|r| held.contains(r));
                    if !any_held {
                        plan.set(transform_entity(entity, m)?);
                        for r in &c.point_refs {
                            if !plan.moves_point(*r)
                                && let Some(SketchEntity::Point(p)) = self.entity_by_id(*r)
                            {
                                plan.move_point(self, *r, m.transform_point(p.point))?;
                            }
                        }
                        continue;
                    }
                    let CurveGeometry::Line(line) = &c.curve else {
                        continue;
                    };
                    let end_held = |i: usize| c.point_refs.get(i).is_some_and(|r| held.contains(r));
                    let start = if end_held(0) {
                        line.start()
                    } else {
                        m.transform_point(line.start())
                    };
                    let end = if end_held(1) {
                        line.end()
                    } else {
                        m.transform_point(line.end())
                    };
                    if !all_finite(start) || !all_finite(end) {
                        return Err(SketchError::EditInput("degenerate_transform"));
                    }
                    let mut stretched = c.clone();
                    stretched.curve = CurveGeometry::Line(SketchLine::new(start, end));
                    plan.set(SketchEntity::Curve(stretched));
                    for (i, r) in c.point_refs.iter().enumerate().take(2) {
                        if !end_held(i) && !plan.moves_point(*r) {
                            plan.move_point(self, *r, if i == 0 { start } else { end })?;
                        }
                    }
                }
                SketchEntity::Text(_) => plan.set(transform_entity(entity, m)?),
            }
        }
        self.reattach(&mut plan, Some(m))?;
        Ok(plan)
    }

    /// Reattach every curve that shares a point the plan moves and is not itself planned
    /// (module rules). `carried` is the edit's transform, when it has one: a curve whose
    /// every defining point moves is carried by it.
    pub(crate) fn reattach(
        &self,
        plan: &mut EditPlan,
        carried: Option<&Matrix4>,
    ) -> Result<(), SketchError> {
        self.propagate_coincident(plan)?;
        let mut replacements = Vec::new();
        let mut point_moves: Vec<(EntityId, Point3)> = Vec::new();
        let mut again = false;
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
            // A curve whose centre moves goes along as it is, and so do its own ends.
            if let [centre] = hits.as_slice()
                && c.point_refs.first() == Some(centre)
                && crate::solve::centre_of(&c.curve).is_some()
            {
                let (old, new) = plan.moved_points[centre];
                let shift = Matrix4::from_translation(new - old);
                let mut moved = c.clone();
                moved.curve = crate::sketch::transform_curve(&c.curve, &shift)?;
                replacements.push(SketchEntity::Curve(moved));
                for r in c.point_refs.iter().skip(1) {
                    if let Some(p) = self.point_now(plan, *r) {
                        point_moves.push((*r, p + (new - old)));
                        again = true;
                    }
                }
                continue;
            }
            if let CurveGeometry::Arc(arc) = &c.curve {
                let (arc, other) = self.follow_arc(plan, c, arc, &hits)?;
                replacements.push(arc);
                if let Some(other) = other {
                    point_moves.push(other);
                }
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
        for (id, to) in point_moves {
            plan.move_point(self, id, to)?;
        }
        // The middle of a line that was stretched, or a mirrored point, takes its point
        // along, and the curves on that point follow it.
        if self.follow_pairs(plan)? || again {
            return self.reattach(plan, None);
        }
        Ok(())
    }

    /// An arc that shares one moved end point follows it: its centre stays, its radius
    /// becomes the moved end's distance from the centre, and its other end moves out along
    /// its own radius line to the new radius. A moved centre, both ends moved, or another
    /// curve on the other end (which would have to follow too) rejects the edit. Returns
    /// the reshaped arc and the move of its other end point.
    fn follow_arc(
        &self,
        plan: &EditPlan,
        c: &SketchCurve,
        arc: &Arc3D,
        hits: &[EntityId],
    ) -> Result<(SketchEntity, Option<(EntityId, Point3)>), SketchError> {
        let conflict = || SketchError::EditInput("attached_curve_conflict");
        let [hit] = hits else {
            return Err(conflict());
        };
        if c.point_refs.first() == Some(hit) {
            return Err(conflict());
        }
        let (old, new) = plan.moved_points[hit];
        let moved_start = old.distance_to(arc.start_point()) <= old.distance_to(arc.end_point());
        let centre = arc.center();
        let radius = new.distance_to(centre);
        let x = arc.reference_vector();
        let y = arc.normal().cross(x);
        let v = new - centre;
        let angle = v.dot(y).atan2(v.dot(x));
        let old_end_angle = arc.start_angle() + arc.sweep();
        let (start, end) = if moved_start {
            let sweep = (old_end_angle - angle).rem_euclid(std::f64::consts::TAU);
            (angle, angle + sweep)
        } else {
            let sweep = (angle - arc.start_angle()).rem_euclid(std::f64::consts::TAU);
            (arc.start_angle(), arc.start_angle() + sweep)
        };
        if radius.is_nan() || radius <= REF_TOL || end - start <= 0.0 {
            return Err(conflict());
        }
        let reshaped = Arc3D::create_proper(centre, arc.normal(), x, radius, start, end)
            .map_err(|_| conflict())?;
        let other_at = if moved_start {
            reshaped.end_point()
        } else {
            reshaped.start_point()
        };
        let old_other = if moved_start {
            arc.end_point()
        } else {
            arc.start_point()
        };
        let other = c.point_refs.iter().copied().skip(1).find(|r| {
            r != hit
                && matches!(self.entity_by_id(*r),
                    Some(SketchEntity::Point(q)) if q.point.distance_to(old_other) <= REF_TOL)
        });
        if let Some(o) = other
            && self.iter().any(|e| {
                matches!(e, SketchEntity::Curve(k) if k.id != c.id && k.point_refs.contains(&o))
            })
        {
            return Err(conflict());
        }
        let mut followed = c.clone();
        followed.curve = CurveGeometry::Arc(reshaped);
        Ok((SketchEntity::Curve(followed), other.map(|o| (o, other_at))))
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
