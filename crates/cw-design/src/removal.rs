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
use cw_brep::BRepBody;
use cw_math::{CurveEvaluator, Point3};
use cw_topology::{EdgeId, FaceId};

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

    /// The edges and faces the feature was given by their number in a body: the body's place,
    /// whether it is an edge, and the number.
    fn picks_mut(&mut self) -> Vec<(usize, bool, &mut usize)> {
        match self {
            Self::Hole {
                face: Some((body, face)),
                ..
            } => vec![(*body, false, face)],
            Self::SolidBlend { groups, .. } => groups
                .iter_mut()
                .flatten()
                .map(|(body, edge)| (*body, true, edge))
                .collect(),
            Self::SolidShell { body, openings, .. } => {
                openings.iter_mut().map(|f| (*body, false, f)).collect()
            }
            _ => Vec::new(),
        }
    }

    fn picks(&self) -> Vec<(usize, bool, usize)> {
        let mut copy = self.clone();
        copy.picks_mut()
            .into_iter()
            .map(|(body, edge, item)| (body, edge, *item))
            .collect()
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
            let slots = geometry
                .map(FeatureGeometry::body_slots)
                .unwrap_or_default();
            let given: Vec<Option<Slot>> = (slots.iter())
                .map(|slot| {
                    let mut own = before.iter().filter(|b| b.0 == entry.component);
                    own.nth(*slot).copied()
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
                        .zip(&slots)
                        .map(|(b, old)| match b {
                            Some(b) => own.iter().position(|k| *k == b).unwrap_or(GONE),
                            None => *old,
                        })
                        .collect();
                    if slots != places {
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

    /// Tells a feature the numbers its edges and faces have now.
    pub(crate) fn set_picks(&mut self, entry: u64, items: &[usize]) -> DesignResult<()> {
        let picks = (self.feature_geometry.get_mut(&entry))
            .map(FeatureGeometry::picks_mut)
            .unwrap_or_default();
        if picks.len() != items.len() {
            return Err(DesignError::internal(
                "the feature has other edges or faces",
            ));
        }
        for ((_, _, pick), item) in picks.into_iter().zip(items) {
            *pick = *item;
        }
        Ok(())
    }

    /// The bodies a feature was given, by its places among those before it.
    fn given_bodies(&self, at: usize) -> Vec<Option<Slot>> {
        let entry = &self.entries[at];
        let slots = (self.feature_geometry.get(&entry.index))
            .map(FeatureGeometry::body_slots)
            .unwrap_or_default();
        if slots.is_empty() {
            return Vec::new();
        }
        let before = self.slots_before(at);
        let own: Vec<&Slot> = before.iter().filter(|b| b.0 == entry.component).collect();
        slots.iter().map(|i| own.get(*i).map(|b| **b)).collect()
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
    /// Runs `with` while the marker is at the end and nothing is suppressed, where every
    /// feature has the bodies it was given, and puts both back.
    fn at_end<T>(&mut self, with: impl FnOnce(&State) -> T) -> DesignResult<T> {
        self.begin_transaction("delete");
        let result = self.show_all().map(|_| with(&self.state));
        self.abort_transaction()?;
        result
    }

    /// Moves the marker to the end and lets nothing be suppressed; the entries that were.
    fn show_all(&mut self) -> DesignResult<Vec<u64>> {
        self.move_marker(self.state.entries.len())?;
        let suppressed: Vec<u64> = (self.state.entries.iter())
            .filter(|e| e.suppressed)
            .map(|e| e.index)
            .collect();
        if !suppressed.is_empty() {
            let op = Op::SetSuppressed(suppressed.clone(), false);
            self.commit("delete", true, vec![op])?;
        }
        Ok(suppressed)
    }

    fn deletable_entries(&self, keys: &[EntryKey]) -> DesignResult<BTreeSet<u64>> {
        let mut picked = BTreeSet::new();
        for key in keys {
            picked.insert(self.entry_index(*key)?);
        }
        Ok(picked)
    }

    /// Moves the marker without an undo step of its own.
    fn move_marker(&mut self, to: usize) -> DesignResult<()> {
        if self.state.marker == to {
            return Ok(());
        }
        self.commit("delete", true, vec![Op::SetMarker(to)])
    }

    /// The bodies of the active component as they are before an entry, by what they are.
    fn bodies_before(&mut self, entry: u64) -> DesignResult<BTreeMap<Slot, BRepBody>> {
        let at = self
            .state
            .pos(entry)
            .ok_or_else(|| DesignError::internal("the feature no longer exists"))?;
        self.move_marker(at)?;
        let (bodies, owners) = (self.solid_bodies(), self.solid_body_components());
        Ok((self.solid_body_keys().into_iter())
            .map(|(i, k)| ((owners[i].index, k.source, k.ordinal), bodies[i].clone()))
            .collect())
    }

    /// Deletes entries inside an open transaction group. The features that stay keep the
    /// bodies, edges and faces they were given; those that lost an edge or a face are
    /// returned.
    fn delete_and_follow(&mut self, picked: &BTreeSet<u64>) -> DesignResult<Vec<u64>> {
        let marker = self.state.marker;
        let gone_before = (self.state.entries.iter().take(marker))
            .filter(|e| picked.contains(&e.index))
            .count();
        let mut suppressed = self.show_all()?;
        suppressed.retain(|e| !picked.contains(e));
        // What the features were given.
        let stay: Vec<(usize, u64)> = (self.state.entries.iter().enumerate())
            .filter(|(_, e)| !picked.contains(&e.index))
            .map(|(at, e)| (at, e.index))
            .collect();
        let given: Vec<(u64, Vec<Option<Slot>>)> = (stay.iter())
            .map(|(at, e)| (*e, self.state.given_bodies(*at)))
            .filter(|(_, bodies)| !bodies.is_empty())
            .collect();
        // Whatever was made of a changed body, a copy as well, may have changed with it.
        let first = (self.state.entries.iter())
            .position(|e| picked.contains(&e.index))
            .unwrap_or(0);
        let held: Vec<_> = (given.iter())
            .filter(|(entry, _)| self.state.pos(*entry).is_some_and(|at| at > first))
            .map(|(entry, _)| (*entry, self.state.feature_geometry[entry].picks()))
            .filter(|(_, picks)| !picks.is_empty())
            .collect();
        let mut shapes = Vec::new();
        for (entry, picks) in held {
            let component = (self.state.entry(entry)).map_or(0, |e| e.component);
            let before = self.bodies_before(entry)?;
            let own: Vec<(&Slot, &BRepBody)> =
                before.iter().filter(|(s, _)| s.0 == component).collect();
            // In the order of the component's bodies, as the places count them.
            let at = self.state.pos(entry).unwrap_or(0);
            let order: Vec<Slot> = (self.state.slots_before(at).into_iter())
                .filter(|s| s.0 == component)
                .collect();
            let picks: Vec<_> = (picks.iter())
                .map(|(body, edge, item)| {
                    let slot = *order.get(*body)?;
                    let shape = own.iter().find(|(s, _)| **s == slot)?.1.clone();
                    let count = if *edge {
                        shape.edges().len()
                    } else {
                        shape.faces().len()
                    };
                    if *item >= count {
                        return None;
                    }
                    Some((slot, shape, *edge, *item))
                })
                .collect();
            shapes.push((entry, picks));
        }
        self.move_marker(self.state.entries.len())?;
        let plan = self.state.plan_removal(picked, false);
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
        self.follow_bodies(&given)?;
        let mut lost = Vec::new();
        for (entry, picks) in shapes {
            let now = self.bodies_before(entry)?;
            let old = self.state.feature_geometry[&entry].picks();
            let items: Vec<usize> = (picks.iter())
                .zip(&old)
                .map(|(pick, old)| match pick {
                    Some((slot, was, edge, item)) => (now.get(slot))
                        .and_then(|now| same_item(was, *item, now, *edge))
                        .unwrap_or(GONE),
                    // What was not there before was not lost now.
                    None => old.2,
                })
                .collect();
            if (picks.iter().zip(&items)).any(|(pick, item)| pick.is_some() && *item == GONE) {
                lost.push(entry);
            }
            if old.iter().map(|p| p.2).ne(items.iter().copied()) {
                self.commit("delete", true, vec![Op::SetPicks { entry, items }])?;
            }
        }
        self.move_marker(self.state.entries.len())?;
        self.follow_bodies(&given)?;
        if !suppressed.is_empty() {
            self.commit("delete", true, vec![Op::SetSuppressed(suppressed, true)])?;
        }
        self.move_marker(marker - gone_before)?;
        Ok(lost)
    }

    /// Checks the places of the bodies features were given against the bodies there are, in
    /// timeline order, and corrects them.
    fn follow_bodies(&mut self, given: &[(u64, Vec<Option<Slot>>)]) -> DesignResult<()> {
        for (entry, bodies) in given {
            let Some(at) = self.state.pos(*entry) else {
                continue;
            };
            let component = self.state.entries[at].component;
            let own: Vec<Slot> = (self.state.slots_before(at).into_iter())
                .filter(|b| b.0 == component)
                .collect();
            let old = self.state.feature_geometry[entry].body_slots();
            let places: Vec<usize> = (bodies.iter().zip(&old))
                .map(|(b, old)| match b {
                    Some(b) => own.iter().position(|k| k == b).unwrap_or(GONE),
                    None => *old,
                })
                .collect();
            if old != places {
                let entry = *entry;
                self.commit("delete", true, vec![Op::SetBodySlots { entry, places }])?;
            }
        }
        Ok(())
    }

    /// The entries that depend on some, directly or through others, in timeline order: they
    /// use a body, an edge, a face, a sketch or a value of theirs.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn deletion_dependents(&mut self, keys: &[EntryKey]) -> DesignResult<Vec<EntryKey>> {
        api(|| {
            let picked = self.deletable_entries(keys)?;
            let mut all = picked.clone();
            loop {
                let plan = self.at_end(|s| s.plan_removal(&all, true))?;
                all.extend(plan.dependents);
                // Deleted for a try, to see which features miss an edge or a face.
                self.begin_transaction("delete");
                let lost = self.delete_and_follow(&all);
                self.abort_transaction()?;
                let lost = lost?;
                if lost.is_empty() {
                    break;
                }
                all.extend(lost);
            }
            Ok((self.state.entries.iter())
                .map(|e| e.index)
                .filter(|i| all.contains(i) && !picked.contains(i))
                .map(|i| self.state.entry_key(i))
                .collect())
        })
    }

    /// Deletes entries as one undo step; the features that stay keep their bodies, edges and
    /// faces. False without a change when one of them cannot be deleted.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn delete_objects(&mut self, keys: &[EntryKey]) -> DesignResult<bool> {
        api(|| {
            let picked = self.deletable_entries(keys)?;
            if picked.is_empty() || picked.iter().any(|i| !self.deletable(*i)) {
                return Ok(false);
            }
            self.begin_transaction("delete");
            if let Err(e) = self.delete_and_follow(&picked) {
                self.abort_transaction()?;
                return Err(e);
            }
            self.commit_transaction();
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

/// How far a point may be off a surface to lie on it, cm.
const ON_SURFACE: f64 = 1e-6;

/// Points along an edge: its ends and some between.
fn edge_samples(body: &BRepBody, edge: EdgeId) -> Vec<Point3> {
    let topology = body.topology();
    let Some(e) = topology.edge(edge) else {
        return Vec::new();
    };
    let mut out: Vec<Point3> = [e.start, e.end]
        .iter()
        .filter_map(|v| topology.vertex(*v).map(|v| v.point))
        .collect();
    if let Some(curve) = &e.curve {
        let range = e.range.unwrap_or_else(|| curve.parameter_range());
        if range.is_bounded() {
            out.extend((1..4).filter_map(|i| {
                let t = range.start + (range.end - range.start) * f64::from(i) / 4.0;
                curve.point_at(t).ok()
            }));
        }
    }
    out
}

/// The middle of points.
fn middle(points: &[Point3]) -> [f64; 3] {
    let n = points.len().max(1) as f64;
    let sum = |c: fn(&Point3) -> f64| points.iter().map(c).sum::<f64>() / n;
    [sum(|p| p.x), sum(|p| p.y), sum(|p| p.z)]
}

/// A face by its surface and points on its border.
fn face_samples(body: &BRepBody, face: FaceId) -> Vec<Point3> {
    (body.topology().face_edges(face).into_iter())
        .flat_map(|e| edge_samples(body, e))
        .collect()
}

/// Whether two faces of two bodies lie on one surface.
fn on_one_surface(a: (&BRepBody, FaceId), b: (&BRepBody, FaceId)) -> bool {
    let lies = |p: (&BRepBody, FaceId), q: (&BRepBody, FaceId)| {
        q.0.topology().face(q.1).is_some_and(|f| {
            face_samples(p.0, p.1)
                .iter()
                .all(|p| f.surface.distance_to(*p) <= ON_SURFACE)
        })
    };
    lies(a, b) && lies(b, a)
}

/// The number an edge or a face of a body has in the body as it is `now`: the nearest of
/// those between the same surfaces, or on the same one.
fn same_item(was: &BRepBody, item: usize, now: &BRepBody, edge: bool) -> Option<usize> {
    let far = |a: &[Point3], b: &[Point3]| {
        let (a, b) = (middle(a), middle(b));
        (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>()
    };
    let nearest = |found: Vec<(f64, usize)>| {
        (found.into_iter())
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|f| f.1)
    };
    if !edge {
        let id = *was.faces().get(item)?;
        let points = face_samples(was, id);
        return nearest(
            (now.faces().iter().enumerate())
                .filter(|(_, f)| on_one_surface((was, id), (now, **f)))
                .map(|(i, f)| (far(&points, &face_samples(now, *f)), i))
                .collect(),
        );
    }
    let id = *was.edges().get(item)?;
    let points = edge_samples(was, id);
    let sides = was.topology().edge_faces(id);
    nearest(
        (now.edges().iter().enumerate())
            .filter(|(_, e)| {
                let others = now.topology().edge_faces(**e);
                let meets = |a: FaceId, b: FaceId| on_one_surface((was, a), (now, b));
                match (sides.as_slice(), others.as_slice()) {
                    ([a, b], [c, d]) => {
                        meets(*a, *c) && meets(*b, *d) || meets(*a, *d) && meets(*b, *c)
                    }
                    ([a], [c]) => meets(*a, *c),
                    _ => false,
                }
            })
            .map(|(i, e)| (far(&points, &edge_samples(now, *e)), i))
            .collect(),
    )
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
    fn a_tool_that_comes_back_does_not_take_the_place_of_a_new_half() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let cut = d.add_combine(2, &[1], 1, false).unwrap();
        d.add_split_body(0, [0.0; 3], [1.0, 0.0, 0.0]).unwrap();
        let half = d.solid_body_keys()[&1];
        let away = [
            1., 0., 0., 50., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
        ];
        d.add_move_bodies(&[1], away, false).unwrap();
        assert_eq!(d.deletion_dependents(&[keys[2]]).unwrap(), [cut]);
        assert!(d.delete_objects(&[keys[2], cut]).unwrap());
        let bodies = d.solid_bodies();
        for (i, key) in d.solid_body_keys() {
            let far = bodies[i].bounding_box().min.x > 40.0;
            assert_eq!(far, key == half, "{key:?}");
        }
    }

    #[test]
    fn a_fillet_goes_with_the_chamfer_whose_edge_it_rounds() {
        let (mut d, _) = boxes(&["4 cm"]);
        let group = |slot| crate::EdgeGroup {
            slots: vec![(0, slot)],
            size: "2 mm".to_owned(),
            tangent: false,
        };
        let square = d.solid_bodies()[0].clone();
        let chamfer = d.blend_solid_edges(&[group(0)], true, true).unwrap();
        let beveled = d.solid_bodies()[0].clone();
        // an edge the chamfer made, and one there was before that it did not reach
        let old: Vec<Option<usize>> = (0..beveled.edges().len())
            .map(|e| same_item(&beveled, e, &square, true))
            .collect();
        let made = old.iter().position(Option::is_none).unwrap();
        let (kept, before) = (old.iter().enumerate())
            .filter_map(|(now, was)| was.map(|w| (now, w)))
            .find(|(now, was)| now != was)
            .unwrap();
        let on_chamfer = d.blend_solid_edges(&[group(made)], false, true).unwrap();
        assert_eq!(d.deletion_dependents(&[chamfer]).unwrap(), [on_chamfer]);
        assert!(d.delete_object(on_chamfer).unwrap());
        let other = d.blend_solid_edges(&[group(kept)], false, true).unwrap();
        assert_eq!(d.deletion_dependents(&[chamfer]).unwrap(), []);
        assert!(d.delete_object(chamfer).unwrap());
        let Some(FeatureGeometry::SolidBlend { groups, .. }) = d.feature_geometry(other).unwrap()
        else {
            panic!("a blend")
        };
        assert_eq!(groups, [[(0, before)]]);
        assert!(volumes(&d)[0] < 8.0);
    }

    #[test]
    fn a_fillet_on_a_copy_goes_with_the_chamfer_that_was_copied() {
        let (mut d, _) = boxes(&["4 cm"]);
        let group = |body, slot| crate::EdgeGroup {
            slots: vec![(body, slot)],
            size: "2 mm".to_owned(),
            tangent: false,
        };
        let square = d.solid_bodies()[0].clone();
        let chamfer = d.blend_solid_edges(&[group(0, 0)], true, true).unwrap();
        let away = [
            1., 0., 0., 50., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
        ];
        let copy = d.add_move_bodies(&[0], away, true).unwrap();
        let beveled = d.solid_bodies()[0].clone();
        let made = (0..beveled.edges().len())
            .find(|e| same_item(&beveled, *e, &square, true).is_none())
            .unwrap();
        let fillet = d.blend_solid_edges(&[group(1, made)], false, true).unwrap();
        assert_ne!(copy, fillet);
        assert_eq!(d.deletion_dependents(&[chamfer]).unwrap(), [fillet]);
    }

    #[test]
    fn suppressed_features_are_neither_dependents_nor_changed() {
        let (mut d, keys) = boxes(&["2 cm", "4 cm"]);
        let group = crate::EdgeGroup {
            slots: vec![(1, 0)],
            size: "2 mm".to_owned(),
            tangent: false,
        };
        let fillet = d.blend_solid_edges(&[group], false, true).unwrap();
        let whole = volumes(&d)[1];
        for key in [fillet, keys[1]] {
            d.set_entry_suppressed(key, true).unwrap();
        }
        assert_eq!(d.deletion_dependents(&[keys[0]]).unwrap(), []);
        assert!(d.delete_object(keys[0]).unwrap());
        assert!(volumes(&d).is_empty());
        for key in [keys[1], fillet] {
            assert!(d.is_suppressed(key).unwrap());
            d.set_entry_suppressed(key, false).unwrap();
        }
        assert_eq!(volumes(&d), [whole]);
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
