//! Configuration targets beyond parameters, suppression, visibility and properties:
//! feature aspects (joint flip and snaps). Activating a row applies an aspect by
//! redefining its feature, which recomputes it.

use super::table::{Cell, FeatureAspect, Target};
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
            _ => None,
        }
    }

    /// Writes an aspect, insert or asset cell into the model.
    pub(crate) fn config_write_extra(
        &mut self,
        target: &Target,
        cell: &Cell,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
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
