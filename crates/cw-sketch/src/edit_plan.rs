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

use cw_math::{Matrix4, Point3};

use crate::entity::{CurveGeometry, EntityId, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, all_finite, transform_entity};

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
    /// Plan a similarity transform `m` of the entities `ids`: each entity is transformed,
    /// the defining points of every transformed curve travel with it, and the other curves
    /// sharing a moved point are reattached (module rules).
    pub(crate) fn plan_transform(
        &self,
        ids: &[EntityId],
        m: &Matrix4,
    ) -> Result<EditPlan, SketchError> {
        let mut plan = EditPlan::default();
        for id in ids {
            let Some(entity) = self.entity_by_id(*id) else {
                continue;
            };
            if plan.planned(*id).is_some() {
                continue;
            }
            match entity {
                SketchEntity::Point(p) => {
                    let to = m.transform_point(p.point);
                    if !all_finite(to) {
                        return Err(SketchError::EditInput("degenerate_transform"));
                    }
                    let mut moved = p.clone();
                    moved.point = to;
                    plan.moved_points.insert(*id, (p.point, to));
                    plan.set(SketchEntity::Point(moved));
                }
                SketchEntity::Curve(c) => {
                    plan.set(transform_entity(entity, m)?);
                    for r in &c.point_refs {
                        if plan.moves_point(*r) || ids.contains(r) {
                            continue;
                        }
                        if let Some(SketchEntity::Point(p)) = self.entity_by_id(*r) {
                            plan.move_point(self, *r, m.transform_point(p.point))?;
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
