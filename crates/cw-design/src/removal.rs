//! Deleting timeline entries and bodies: what depends on them, and the features that stay
//! keep the bodies they were given.
//!
//! Features name their bodies by the place among the component's bodies just before them.
//! When an entry goes, those places move, so the features after it are told the new ones.

use std::collections::{BTreeMap, BTreeSet};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::FeatureGeometry;
use crate::journal::Op;
use crate::recompute::supported_dependencies;
use crate::state::State;
use crate::types::{BodyKey, ComponentKey, EntryKey, OccurrencePath};

/// The selector whose edges lead to the entries that go with a deleted one.
const DEPENDENT_SELECTOR: u32 = 3;

/// The place of a body that is no longer there.
const GONE: usize = usize::MAX;

/// A body by its component, the entry that made it and its ordinal there.
type Slot = (u64, u64, u32);

/// What goes with the deletion of entries, and the new body places of those that stay.
#[derive(Debug, Default)]
struct Plan {
    /// The entries that depend on the deleted ones, in timeline order.
    dependents: Vec<u64>,
    /// The entries whose places change, with all their places.
    moved: Vec<(u64, Vec<usize>)>,
}

impl FeatureGeometry {
    /// The component-local places of the bodies the feature was given, always in one order.
    pub(crate) fn body_slots_mut(&mut self) -> Vec<&mut usize> {
        match self {
            Self::Hole {
                face: Some((body, _)),
                ..
            }
            | Self::SplitBody { body, .. }
            | Self::Shell { body, .. }
            | Self::SolidShell { body, .. }
            | Self::EdgeFlange { body, .. }
            | Self::DetailedFlange { body, .. }
            | Self::Hem { body, .. }
            | Self::SheetBend { body, .. }
            | Self::Unfold { body, .. }
            | Self::Refold { body, .. }
            | Self::SheetCorners { body, .. }
            | Self::CornerClosure { body, .. }
            | Self::SheetRip { body, .. }
            | Self::Rest { body, .. }
            | Self::Lip { body, .. }
            | Self::SnapFit { body, .. } => vec![body],
            Self::JoinBend { body, mate, .. } => vec![body, mate],
            Self::Combine { target, tools, .. } => {
                std::iter::once(target).chain(tools.iter_mut()).collect()
            }
            Self::MoveBodies { bodies, .. }
            | Self::ScaleBodies { bodies, .. }
            | Self::RemoveBodies { bodies }
            | Self::PlaneSplit { bodies, .. }
            | Self::TranslateBodies { bodies, .. }
            | Self::AxisMove { bodies, .. }
            | Self::ScaleAtPoint { bodies, .. }
            | Self::BodyPattern { bodies, .. }
            | Self::SelectedBoss { bodies, .. } => bodies.iter_mut().collect(),
            Self::SolidBlend { groups, .. } => {
                groups.iter_mut().flatten().map(|(body, _)| body).collect()
            }
            _ => Vec::new(),
        }
    }

    fn body_slots(&self) -> Vec<usize> {
        let mut copy = self.clone();
        copy.body_slots_mut().into_iter().map(|b| *b).collect()
    }

    /// The entries named by the feature itself, besides its sketches.
    fn named_entries(&self) -> Vec<u64> {
        match self {
            Self::RectangularPattern { features, .. }
            | Self::CircularPattern { features, .. }
            | Self::Mirror { features, .. } => features.clone(),
            Self::ImportedCombine { target, tools, .. } => std::iter::once(*target)
                .chain(tools.iter().copied())
                .collect(),
            Self::JoinBend { source, other, .. } => vec![*source, *other],
            other => other.sheet_input().into_iter().map(|s| s.0).collect(),
        }
    }
}

impl State {
    /// The bodies before the entry at a timeline position.
    fn slots_before(&self, position: usize) -> Vec<Slot> {
        self.history_bodies_before(position)
            .iter()
            .map(|b| (b.component, b.source, b.ordinal))
            .collect()
    }

    /// Follows the bodies along the timeline with and without the entries `picked`, and
    /// without those that depend on them when they are to go `along`.
    fn plan_removal(&self, picked: &BTreeSet<u64>, along: bool) -> Plan {
        let mut plan = Plan::default();
        let mut doomed = picked.clone();
        let mask = supported_dependencies(DEPENDENT_SELECTOR);
        let mut before = self.slots_before(0);
        // The bodies there are without the doomed entries.
        let mut kept = before.clone();
        for (at, entry) in self.entries.iter().enumerate() {
            let after = self.slots_before(at + 1);
            let geometry = self.feature_geometry.get(&entry.index);
            let given: Vec<Option<Slot>> = geometry
                .map(FeatureGeometry::body_slots)
                .unwrap_or_default()
                .into_iter()
                .map(|slot| {
                    let mut own = before.iter().filter(|b| b.0 == entry.component);
                    own.nth(slot).copied()
                })
                .collect();
            if along && !doomed.contains(&entry.index) && !entry.is_group() {
                let of_doomed = |b: &Slot| doomed.contains(&b.1);
                let depends = given.iter().flatten().any(of_doomed)
                    || before.iter().any(|b| of_doomed(b) && !after.contains(b))
                    || (self.modified_bodies(entry.index).iter()).any(|b| doomed.contains(&b.0))
                    || geometry.is_some_and(|g| {
                        let named = g.named_entries();
                        (named.iter().chain(&g.section_sketches())).any(|e| doomed.contains(e))
                    })
                    || (self.sketches.profile_inputs.get(&entry.index))
                        .is_some_and(|p| doomed.contains(&p.sketch))
                    || !self.suppliers_with(entry.index, mask).is_disjoint(&doomed);
                if depends {
                    doomed.insert(entry.index);
                    plan.dependents.push(entry.index);
                }
            }
            if !doomed.contains(&entry.index) {
                if !given.is_empty() {
                    let own: Vec<&Slot> = kept.iter().filter(|b| b.0 == entry.component).collect();
                    let places: Vec<usize> = given
                        .iter()
                        .map(|b| own.iter().position(|k| Some(**k) == *b).unwrap_or(GONE))
                        .collect();
                    if geometry.is_some_and(|g| g.body_slots() != places) {
                        plan.moved.push((entry.index, places));
                    }
                }
                kept.retain(|b| !before.contains(b) || after.contains(b));
                for (i, body) in after.iter().enumerate() {
                    if !before.contains(body) {
                        let next = after[i + 1..]
                            .iter()
                            .find_map(|b| kept.iter().position(|k| k == b));
                        kept.insert(next.unwrap_or(kept.len()), *body);
                    }
                }
            }
            before = after;
        }
        plan
    }

    /// Tells a feature the places its bodies have now.
    pub(crate) fn set_body_slots(&mut self, entry: u64, places: &[usize]) -> DesignResult<()> {
        let slots = self
            .feature_geometry
            .get_mut(&entry)
            .map(FeatureGeometry::body_slots_mut)
            .unwrap_or_default();
        if slots.len() != places.len() {
            return Err(DesignError::internal("the feature has other bodies"));
        }
        for (slot, place) in slots.into_iter().zip(places) {
            *slot = *place;
        }
        Ok(())
    }

    /// Takes bodies out of a direct design.
    pub(crate) fn remove_direct_bodies(&mut self, bodies: &[(u64, u32)]) {
        self.direct_bodies.retain(|b| {
            let key = (b.source, b.ordinal);
            if !bodies.contains(&key) {
                return true;
            }
            if self.frozen.remove(&key).is_some() {
                self.baked_bodies = self.baked_bodies.saturating_sub(1);
            }
            self.frozen_forms.remove(&key);
            self.body_bulbs.remove(&key);
            false
        });
    }
}

impl Design {
    /// Runs `with` while the marker is at the end, where every feature has its bodies, and
    /// puts it back unless `with` changed the design for good.
    fn at_end<T>(&mut self, with: impl FnOnce(&State) -> T) -> DesignResult<T> {
        if self.state.marker == self.state.entries.len() {
            return Ok(with(&self.state));
        }
        self.begin_transaction("delete");
        let end = self.state.entries.len();
        let result = self
            .commit("delete", true, vec![Op::SetMarker(end)])
            .map(|()| with(&self.state));
        self.abort_transaction()?;
        result
    }

    fn deletable_entries(&self, keys: &[EntryKey]) -> DesignResult<BTreeSet<u64>> {
        let mut picked = BTreeSet::new();
        for key in keys {
            picked.insert(self.entry_index(*key)?);
        }
        Ok(picked)
    }

    /// The entries that depend on some, directly or through others, in timeline order: they
    /// use a body, a sketch or a value of theirs.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn deletion_dependents(&mut self, keys: &[EntryKey]) -> DesignResult<Vec<EntryKey>> {
        api(|| {
            let picked = self.deletable_entries(keys)?;
            let plan = self.at_end(|s| s.plan_removal(&picked, true))?;
            Ok(plan
                .dependents
                .into_iter()
                .map(|i| self.state.entry_key(i))
                .collect())
        })
    }

    /// Deletes entries as one undo step; the features that stay keep their bodies. False
    /// without a change when one of them cannot be deleted.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn delete_objects(&mut self, keys: &[EntryKey]) -> DesignResult<bool> {
        api(|| {
            let picked = self.deletable_entries(keys)?;
            if picked.is_empty() || picked.iter().any(|i| !self.deletable(*i)) {
                return Ok(false);
            }
            let plan = self.at_end(|s| s.plan_removal(&picked, false))?;
            // Consumers go before what they consume.
            let doomed: Vec<u64> = (self.state.entries.iter().rev())
                .map(|e| e.index)
                .filter(|i| picked.contains(i))
                .collect();
            let mut ops = vec![Op::DeleteEntries(doomed)];
            ops.extend(
                plan.moved
                    .into_iter()
                    .map(|(entry, places)| Op::SetBodySlots { entry, places }),
            );
            self.commit("delete", true, ops)?;
            Ok(true)
        })
    }

    /// Whether some of the bodies came of a split or were split later on, so that deleting
    /// what made them undoes more than the body.
    ///
    /// # Errors
    /// Code 2 when the history does not replay.
    pub fn bodies_are_split(&mut self, bodies: &[BodyKey]) -> DesignResult<bool> {
        let picked: Vec<(u64, u32)> = bodies.iter().map(|b| (b.source, b.ordinal)).collect();
        self.at_end(|s| {
            let split = |e: u64| {
                matches!(
                    s.feature_geometry.get(&e),
                    Some(FeatureGeometry::SplitBody { .. } | FeatureGeometry::PlaneSplit { .. })
                )
            };
            s.entries.iter().enumerate().any(|(at, e)| {
                split(e.index) && {
                    let before = s.slots_before(at);
                    let own: Vec<_> = before.iter().filter(|b| b.0 == e.component).collect();
                    let slots = s.feature_geometry[&e.index].body_slots();
                    picked.iter().any(|p| p.0 == e.index)
                        || (slots.iter().filter_map(|i| own.get(*i)))
                            .any(|b| picked.contains(&(b.1, b.2)))
                }
            })
        })
    }

    /// Whether every occurrence on a path is still there.
    #[must_use]
    pub fn occurrence_exists(&self, path: &OccurrencePath) -> bool {
        self.path_indices(path).is_ok()
    }

    /// Runs `with` for each component with what belongs to it while that component is the
    /// active one, and activates the one that was again.
    ///
    /// # Errors
    /// The first of `with`, or code 2 for a component that is not placed.
    pub fn in_components<T>(
        &mut self,
        each: BTreeMap<ComponentKey, T>,
        mut with: impl FnMut(&mut Self, T) -> DesignResult<()>,
    ) -> DesignResult<()> {
        let was = self.state.active.clone();
        let mut result = Ok(());
        for (component, of_it) in each {
            result = (self.state.path_to_component(component.index))
                .ok_or_else(|| DesignError::internal("the component is not placed"))
                .and_then(|path| self.activate_path(path))
                .and_then(|()| with(self, of_it));
            if result.is_err() {
                break;
            }
        }
        self.activate_path(was).and(result)
    }

    fn activate_path(&mut self, path: Vec<u64>) -> DesignResult<()> {
        if self.state.active == path {
            return Ok(());
        }
        self.commit("activate", false, vec![Op::Activate(path)])
    }

    /// Deletes bodies of a direct design: one undo step.
    ///
    /// # Errors
    /// Code 3 in a parametric design, for no bodies, or for one that no longer exists.
    pub fn delete_direct_bodies(&mut self, bodies: &[BodyKey]) -> DesignResult<bool> {
        api(|| {
            if self.state.parametric() {
                return Err(DesignError::bad_call("the design is parametric"));
            }
            let picked: Vec<(u64, u32)> = bodies.iter().map(|b| (b.source, b.ordinal)).collect();
            let there = |p: &(u64, u32)| {
                (self.state.direct_bodies.iter()).any(|b| (b.source, b.ordinal) == *p)
            };
            if picked.is_empty()
                || bodies.iter().any(|b| b.design != self.state.uid)
                || !picked.iter().all(there)
            {
                return Err(DesignError::bad_call("the body no longer exists"));
            }
            self.commit("delete", true, vec![Op::DeleteDirectBodies(picked)])?;
            Ok(true)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{PrimitiveShape, SketchPlane};

    fn boxes(sizes: &[&str]) -> (Design, Vec<EntryKey>) {
        let mut d = Design::new_parametric();
        let keys = sizes
            .iter()
            .map(|x| {
                d.add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &[x, "2 cm", "1 cm"],
                    3,
                )
                .unwrap()
            })
            .collect();
        (d, keys)
    }

    fn volumes(d: &Design) -> Vec<f64> {
        (d.solid_bodies().iter())
            .map(|b| (b.volume(1e-6).unwrap() * 1e3).round() / 1e3)
            .collect()
    }

    #[test]
    fn features_keep_their_bodies_when_one_before_them_goes() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let shell = d.add_shell(1, &[], "1 mm").unwrap();
        d.add_combine(0, &[2], 0, false).unwrap();
        let shelled = volumes(&d)[1];
        assert!(shelled < 6.0);
        assert_eq!(d.deletion_dependents(&[keys[1]]).unwrap(), [shell]);
        // the target of the combine went: the combine depends on it, the shell does not
        let with = d.deletion_dependents(&[keys[0]]).unwrap();
        assert_eq!(with.len(), 1);
        let steps = d.undo_labels().len();
        assert!(d.delete_objects(&[&keys[..1], &with].concat()).unwrap());
        assert_eq!(volumes(&d), [shelled, 8.0]);
        assert_eq!(d.undo_labels().len(), steps + 1);
        assert!(d.undo().unwrap());
        assert_eq!(volumes(&d)[1], shelled);
        // without its dependents a body leaves a feature that lost it, and no other shelled
        assert!(d.delete_object(keys[1]).unwrap());
        assert!(!volumes(&d).contains(&shelled));
        assert!(d.undo().unwrap());
        // also from a marker in the middle
        d.set_marker_position(3).unwrap();
        assert!(d.delete_object(keys[2]).unwrap());
        assert!(d.delete_object(keys[0]).unwrap());
        d.move_to_end().unwrap();
        assert_eq!(volumes(&d), [shelled]);
    }

    #[test]
    fn split_bodies_are_known() {
        let (mut d, _) = boxes(&["2 cm", "3 cm"]);
        let keys = |d: &Design| d.solid_body_keys().into_values().collect::<Vec<_>>();
        assert!(!d.bodies_are_split(&keys(&d)).unwrap());
        d.add_split_body(0, [0.0; 3], [1.0, 0.0, 0.0]).unwrap();
        let now = keys(&d);
        assert_eq!(now.len(), 3);
        let split: Vec<bool> = now
            .iter()
            .map(|k| d.bodies_are_split(&[*k]).unwrap())
            .collect();
        assert_eq!(split.iter().filter(|s| **s).count(), 2);
    }

    #[test]
    fn a_direct_design_loses_the_body_itself() {
        let (mut d, _) = boxes(&["2 cm", "3 cm"]);
        d.set_design_type(crate::DesignType::Direct).unwrap();
        let keys: Vec<_> = d.solid_body_keys().into_values().collect();
        assert!(d.delete_direct_bodies(&keys[..1]).unwrap());
        assert_eq!(volumes(&d), [6.0]);
        assert!(d.delete_direct_bodies(&keys[..1]).is_err());
        assert!(d.undo().unwrap());
        assert_eq!(volumes(&d), [4.0, 6.0]);
    }
}
