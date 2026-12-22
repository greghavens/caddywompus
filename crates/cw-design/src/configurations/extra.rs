//! Configuration targets beyond parameters, suppression, visibility and properties:
//! feature aspects (joint flip and snaps), appearances, materials and rules. Activating a row applies an aspect by
//! redefining its feature, which recomputes it.

use super::table::{AssetTarget, Cell, FeatureAspect, Target};
use crate::assets::{AppearanceOwner, AssetOp};
use crate::components::ROOT;
use crate::assemblies::record::{AssemblyOp, RedefineJoint};
use crate::error::DesignResult;
use crate::events::DesignEvent;
use crate::journal::Op;
use crate::state::State;

impl State {
    /// The model value of an aspect, insert or asset target.
    pub(crate) fn config_model_extra(&self, target: &Target) -> Option<Cell> {
        match target {
            Target::Aspect(j, FeatureAspect::JointFlip) => self
                .assemblies
                .joints
                .get(j)
                .map(|r| Cell::Bool(r.is_flipped)),
            Target::Aspect(j, a) if a.is_snap() => {
                let r = self.assemblies.joints.get(j)?;
                let side = if *a == FeatureAspect::JointSnapOne {
                    r.one.as_ref()
                } else {
                    r.two.as_ref()
                };
                // The snap that matches the joint's current side, found among the
                // column's snaps.
                let side = side?;
                self.configs.tables.iter().find_map(|t| {
                    t.columns
                        .iter()
                        .filter(|c| c.target == *target)
                        .find_map(|c| c.snaps.iter().find(|s| s.side == *side))
                        .map(|s| Cell::Snap(s.id.clone()))
                })
            }
            Target::Insert(_) | Target::InsertStandard(_) => self.insert_model_cell(target),
            Target::Appearance(a) => {
                let owner = asset_owner(a);
                self.asset_target_live(&owner)
                    .then(|| Cell::Asset(self.assets.appearance.get(&owner).cloned()))
            }
            Target::Material(AssetTarget::Body(s, o)) => {
                self.body_material(*s, *o).map(|m| Cell::Asset(Some(m)))
            }
            Target::Material(_) => Some(Cell::Asset(Some(self.component_material(ROOT)))),
            Target::SheetMetalRule(c) => self
                .components
                .contains_key(c)
                .then(|| Cell::Asset(self.assets.sheet_metal.get(c).cloned())),
            Target::PlasticRule(c) => self
                .components
                .contains_key(c)
                .then(|| Cell::Asset(self.assets.plastic.get(c).cloned())),
            _ => None,
        }
    }

    fn asset_target_live(&self, owner: &AppearanceOwner) -> bool {
        match owner {
            AppearanceOwner::Root => true,
            AppearanceOwner::Occurrence(p) => self.path_context(p).is_some(),
            AppearanceOwner::Body(s, o) => self
                .bodies()
                .iter()
                .any(|b| b.source == *s && b.ordinal == *o),
        }
    }

    /// Writes an aspect, insert or asset cell into the model.
    pub(crate) fn config_write_extra(
        &mut self,
        target: &Target,
        cell: &Cell,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let asset = match (target, cell) {
            (Target::Appearance(a), Cell::Asset(v)) => {
                Some(AssetOp::Appearance(asset_owner(a), v.clone()))
            }
            (Target::Material(AssetTarget::Body(s, o)), Cell::Asset(Some(m))) => {
                Some(AssetOp::BodyMaterial(*s, *o, Some(m.clone())))
            }
            (Target::Material(_), Cell::Asset(Some(m))) => {
                Some(AssetOp::ComponentMaterial(ROOT, m.clone()))
            }
            (Target::SheetMetalRule(c), Cell::Asset(Some(r))) => {
                Some(AssetOp::SheetMetalRule(*c, r.clone()))
            }
            (Target::PlasticRule(c), Cell::Asset(Some(r))) => {
                Some(AssetOp::PlasticRule(*c, r.clone()))
            }
            _ => None,
        };
        if let Some(op) = asset {
            events.extend(self.apply(&Op::Asset(op))?);
            return Ok(());
        }
        if matches!(target, Target::Insert(_) | Target::InsertStandard(_)) {
            return self.insert_write(target, cell, events);
        }
        let Target::Aspect(j, aspect) = target else {
            return Ok(());
        };
        let Some(r) = self.assemblies.joints.get(j) else {
            return Ok(());
        };
        let mut redefine = RedefineJoint {
            index: *j,
            one: r.one.clone(),
            two: r.two.clone(),
            occurrence_one: r.occurrence_one.clone(),
            occurrence_two: r.occurrence_two.clone(),
            motion: r.motion.clone(),
            flipped: r.is_flipped,
            x_flipped: r.x_flipped,
        };
        match (aspect, cell) {
            (FeatureAspect::JointFlip, Cell::Bool(b)) => redefine.flipped = *b,
            (FeatureAspect::JointSnapOne | FeatureAspect::JointSnapTwo, Cell::Snap(id)) => {
                let side = self.configs.tables.iter().find_map(|t| {
                    t.columns
                        .iter()
                        .filter(|c| c.target == *target)
                        .find_map(|c| c.snaps.iter().find(|s| s.id == *id))
                        .map(|s| s.side.clone())
                });
                let Some(side) = side else {
                    return Ok(());
                };
                if *aspect == FeatureAspect::JointSnapOne {
                    redefine.one = Some(side);
                } else {
                    redefine.two = Some(side);
                }
            }
            _ => return Ok(()),
        }
        events.extend(self.apply(&Op::Assembly(AssemblyOp::RedefineJoint(Box::new(redefine))))?);
        Ok(())
    }
}

/// The appearance owner of an asset target.
pub(crate) fn asset_owner(a: &AssetTarget) -> AppearanceOwner {
    match a {
        AssetTarget::Root => AppearanceOwner::Root,
        AssetTarget::Occurrence(p) => AppearanceOwner::Occurrence(p.clone()),
        AssetTarget::Body(s, o) => AppearanceOwner::Body(*s, *o),
    }
}
