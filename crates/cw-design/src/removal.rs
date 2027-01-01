//! Deleting timeline entries and bodies: what depends on them, and the features that stay
//! keep the bodies they were given.
//!
//! Features name their bodies by the place among the component's bodies just before them,
//! and the design records what made each of those bodies, so that they are found wherever
//! they are when entries before the feature go, are suppressed or move.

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

/// A body by the entry that made it and its ordinal there.
type Made = (u64, u32);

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

    /// Whether two are the same apart from the places of their bodies, which change with
    /// what comes before a feature.
    pub(crate) fn same_but_places(&self, other: &Self) -> bool {
        let (mut a, mut b) = (self.clone(), other.clone());
        for (to, from) in b.body_slots_mut().into_iter().zip(a.body_slots_mut()) {
            *to = *from;
        }
        a == b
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
    /// Whether an operation leaves the bodies that features were given before at their
    /// places, or is of a kind that has nothing to do with them.
    pub(crate) fn leaves_bodies(&self, op: &Op) -> bool {
        match op {
            Op::Sketch(o) => {
                use crate::sketch_geometry::SketchOp as S;
                match o.changed_sketch() {
                    Some(sketch) => !self.deps.iter().any(|d| d.supplier == sketch),
                    // Opening and closing one rolls the timeline.
                    None => matches!(
                        o,
                        S::Point { .. } | S::ProfileInput { .. } | S::SetFixed { .. }
                    ),
                }
            }
            Op::AddSketch(_)
            | Op::AddFeature { .. }
            | Op::AttachGeometry(_)
            | Op::BodiesGiven { .. }
            | Op::AddDependency { .. }
            | Op::AddUserParameter { .. }
            | Op::AddOccurrence { .. }
            | Op::Activate(_)
            | Op::SetLightBulbs(_)
            | Op::RenameEntry(..)
            | Op::Attribute(_)
            | Op::SelectionSet(_) => true,
            _ => false,
        }
    }

    /// The records of bodies still to be made, of features whose bodies are all there.
    pub(crate) fn unrecorded_bodies(&mut self) -> Vec<Op> {
        let mut ops = Vec::new();
        for entry in self.ungiven.clone() {
            if !self.names_bodies(entry) {
                self.ungiven.remove(&entry);
            } else if let Some(bodies) = self.bodies_by_place(entry)
                && bodies.iter().all(Option::is_some)
            {
                ops.push(Op::BodiesGiven { entry, bodies });
            }
        }
        ops
    }

    /// Whether a feature was given bodies.
    pub(crate) fn names_bodies(&self, entry: u64) -> bool {
        (self.feature_geometry.get(&entry)).is_some_and(|g| !g.body_slots().is_empty())
    }

    /// The bodies a feature names by their places, as they are just before it. `None` while
    /// the timeline is rolled back to before that.
    pub(crate) fn bodies_by_place(&self, entry: u64) -> Option<Vec<Option<Made>>> {
        let at = self.pos(entry).filter(|at| *at <= self.marker)?;
        let slots = self.feature_geometry.get(&entry)?.body_slots();
        let component = self.entries[at].component;
        let own: Vec<Made> = (self.history_bodies_before(at).iter())
            .filter(|b| b.component == component)
            .map(|b| (b.source, b.ordinal))
            .collect();
        Some(slots.iter().map(|slot| own.get(*slot).copied()).collect())
    }

    /// The bodies a feature was given.
    fn given(&self, entry: u64) -> Vec<Option<Made>> {
        match self.given_bodies.get(&entry) {
            Some(bodies) => bodies.clone(),
            None if self.names_bodies(entry) => self.bodies_by_place(entry).unwrap_or_default(),
            None => Vec::new(),
        }
    }

    /// The entries that depend on some others, in timeline order: they were given a body
    /// of theirs, change one, or name them or something of theirs.
    fn dependents_of(&self, picked: &BTreeSet<u64>) -> Vec<u64> {
        let mut out = Vec::new();
        let mut doomed = picked.clone();
        let mask = supported_dependencies(DEPENDENT_SELECTOR);
        let bodies_before = |at: usize| -> BTreeSet<Made> {
            (self.history_bodies_before(at).iter())
                .map(|b| (b.source, b.ordinal))
                .collect()
        };
        let mut before = bodies_before(0);
        for (at, entry) in self.entries.iter().enumerate() {
            let after = bodies_before(at + 1);
            let index = entry.index;
            if !doomed.contains(&index) && !entry.is_group() {
                let of_doomed = |b: &Made| doomed.contains(&b.0);
                let geometry = self.feature_geometry.get(&index);
                let depends = self.given(index).iter().flatten().any(of_doomed)
                    || before.difference(&after).any(of_doomed)
                    || self.modified_bodies(index).iter().any(of_doomed)
                    || geometry.is_some_and(|g| {
                        let named = g.named_entries();
                        (named.iter().chain(&g.section_sketches())).any(|e| doomed.contains(e))
                    })
                    || (self.sketches.profile_inputs.get(&index))
                        .is_some_and(|p| doomed.contains(&p.sketch))
                    || !self.suppliers_with(index, mask).is_disjoint(&doomed);
                if depends {
                    doomed.insert(index);
                    out.push(index);
                }
            }
            before = after;
        }
        out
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
        let result = self
            .without_rules(Self::show_all)
            .map(|_| with(&self.state));
        self.abort_transaction()?;
        result
    }

    /// Moves the marker to the end and lets nothing be suppressed; the entries that were.
    fn show_all(&mut self) -> DesignResult<Vec<u64>> {
        self.commit_records("delete")?;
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

    /// The bodies there are before an entry, by what made them.
    fn bodies_before(&mut self, entry: u64) -> DesignResult<BTreeMap<Made, BRepBody>> {
        let at = self
            .state
            .pos(entry)
            .ok_or_else(|| DesignError::internal("the feature no longer exists"))?;
        self.move_marker(at)?;
        let bodies = self.solid_bodies();
        Ok((self.solid_body_keys().into_iter())
            .map(|(i, k)| ((k.source, k.ordinal), bodies[i].clone()))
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
        // Whatever was made of a changed body, a copy as well, may have changed with it.
        let first = (self.state.entries.iter())
            .position(|e| picked.contains(&e.index))
            .unwrap_or(0);
        let held: Vec<u64> = (self.state.entries.iter().skip(first))
            .map(|e| e.index)
            .filter(|e| {
                !picked.contains(e)
                    && (self.state.feature_geometry.get(e)).is_some_and(|g| !g.picks().is_empty())
            })
            .collect();
        let mut shapes = Vec::new();
        for entry in held {
            let geometry = &self.state.feature_geometry[&entry];
            let (picks, slots) = (geometry.picks(), geometry.body_slots());
            let given = self.state.given(entry);
            let before = self.bodies_before(entry)?;
            let picks: Vec<_> = (picks.iter())
                .map(|(place, edge, item)| {
                    let body = (*given.get(slots.iter().position(|s| s == place)?)?)?;
                    let shape = before.get(&body)?.clone();
                    let count = if *edge {
                        shape.edges().len()
                    } else {
                        shape.faces().len()
                    };
                    (*item < count).then_some((body, shape, *edge, *item))
                })
                .collect();
            shapes.push((entry, picks));
        }
        self.move_marker(self.state.entries.len())?;
        // Consumers go before what they consume.
        let doomed: Vec<u64> = (self.state.entries.iter().rev())
            .map(|e| e.index)
            .filter(|i| picked.contains(i))
            .collect();
        self.commit("delete", true, vec![Op::DeleteEntries(doomed)])?;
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
        if !suppressed.is_empty() {
            self.commit("delete", true, vec![Op::SetSuppressed(suppressed, true)])?;
        }
        self.move_marker(marker - gone_before)?;
        Ok(lost)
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
                let more = self.at_end(|s| s.dependents_of(&all))?;
                all.extend(more);
                // Deleted for a try, to see which features miss an edge or a face.
                self.begin_transaction("delete");
                let lost = self.without_rules(|d| d.delete_and_follow(&all));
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
            self.as_one_change("delete", |d| {
                d.delete_and_follow(&picked)?;
                Ok(true)
            })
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
            s.entries.iter().any(|e| {
                split(e.index)
                    && (picked.iter().any(|p| p.0 == e.index)
                        || (s.given(e.index).iter().flatten()).any(|b| picked.contains(b)))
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
    fn a_feature_stays_on_its_body_whatever_is_suppressed_moved_or_deleted() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let group = |slot| crate::EdgeGroup {
            slots: vec![(slot, 0)],
            size: "2 mm".to_owned(),
            tangent: false,
        };
        // made on the last box while the first is suppressed
        d.set_entry_suppressed(keys[0], true).unwrap();
        d.blend_solid_edges(&[group(1)], false, true).unwrap();
        let round = volumes(&d)[1];
        assert!(round < 8.0);
        d.set_entry_suppressed(keys[0], false).unwrap();
        assert_eq!(volumes(&d), [4.0, 6.0, round]);
        assert_eq!(d.deletion_dependents(&[keys[1]]).unwrap(), []);
        d.reorder(keys[2], 0).unwrap();
        assert_eq!(volumes(&d), [round, 4.0, 6.0]);
        assert!(d.delete_object(keys[1]).unwrap());
        assert_eq!(volumes(&d), [round, 4.0]);
        d.set_entry_suppressed(keys[2], true).unwrap();
        assert_eq!(volumes(&d), [4.0]);
        d.set_entry_suppressed(keys[2], false).unwrap();
        assert_eq!(volumes(&d), [round, 4.0]);
        for _ in 0..4 {
            assert!(d.undo().unwrap());
        }
        assert_eq!(volumes(&d), [4.0, 6.0, round]);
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

    /// The design without the record of bodies, as it was saved before it was kept.
    fn older(d: &Design) -> Design {
        let mut journal = d.history().to_vec();
        for t in &mut journal {
            t.ops.retain(|op| !matches!(op, Op::BodiesGiven { .. }));
        }
        Design::from_history(*d.seed(), journal).unwrap()
    }

    #[test]
    fn older_histories_get_the_record_from_when_each_feature_was_made() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let group = |slot, edge| crate::EdgeGroup {
            slots: vec![(slot, edge)],
            size: "2 mm".to_owned(),
            tangent: false,
        };
        d.set_entry_suppressed(keys[0], true).unwrap();
        d.blend_solid_edges(&[group(1, 0)], true, true).unwrap();
        let square = d.solid_bodies()[0].clone();
        let beveled = d.solid_bodies()[1].clone();
        let made = (0..beveled.edges().len())
            .find(|e| {
                let sides = beveled.topology().edge_faces(beveled.edges()[*e]);
                sides.len() == 2 && beveled.edges().len() > square.edges().len() && *e > 0
            })
            .unwrap();
        d.blend_solid_edges(&[group(1, made)], false, true).unwrap();
        let blended = volumes(&d)[1];
        let mut old = older(&d);
        let key = |old: &Design, i: usize| old.timeline_item(i).unwrap().unwrap();
        let second = key(&old, 1);
        assert_eq!(old.deletion_dependents(&[second]).unwrap(), []);
        assert!(old.delete_object(second).unwrap());
        assert_eq!(volumes(&old), [blended]);
        let first = key(&old, 0);
        old.set_entry_suppressed(first, false).unwrap();
        assert_eq!(volumes(&old), [4.0, blended]);
    }

    #[test]
    fn a_smaller_pattern_before_a_feature_leaves_it_its_body() {
        let (mut d, _) = boxes(&["2 cm"]);
        let row = crate::geometry::BodyPattern::Circular {
            origin: [20.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            symmetric: false,
        };
        let pattern = d.pattern_bodies(&[0], row, &["3", "360 deg"], &[]).unwrap();
        for x in ["3 cm", "4 cm"] {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &[x, "2 cm", "1 cm"],
                3,
            )
            .unwrap();
        }
        let shell = d.add_shell(3, &[], "1 mm").unwrap();
        let count = d.entry_parameters(pattern)[0];
        d.set_parameter_expression(count, "2").unwrap();
        let Some(FeatureGeometry::Shell { body, .. }) = d.feature_geometry(shell).unwrap() else {
            panic!("a shell")
        };
        assert_eq!(body, 2);
    }

    #[test]
    fn a_flange_changed_after_another_sheet_went_reopens() {
        use crate::sheet_metal::SheetSide;
        let mut d = Design::new_parametric();
        let mut sheets = Vec::new();
        for x in [0.0, 30.0] {
            let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_two_point_rectangle(sketch, [x, 0.0], [x + 10.0, 6.0])
                .unwrap();
            let side = SheetSide::Positive;
            sheets.push(
                d.add_base_flange(sketch, 0, "2.5 mm", "2.5 mm", side)
                    .unwrap(),
            );
        }
        let sheet = d.solid_bodies()[1].clone();
        let edge = (sheet.edges().into_iter())
            .position(|e| {
                let ends = &edge_samples(&sheet, e)[..2];
                (ends.iter()).all(|p| (p.y - 6.0).abs() < 1e-7 && p.z.abs() < 1e-7)
            })
            .unwrap();
        let wall = d
            .add_edge_flange(sheets[1], &[edge], "20 mm", "90 deg", false)
            .unwrap();
        let bent = volumes(&d)[1];
        assert!(d.delete_object(sheets[0]).unwrap());
        assert_eq!(volumes(&d), [bent]);
        d.set_flange_radius_override(wall, Some("4 mm")).unwrap();
        let changed = volumes(&d);
        assert_ne!(changed, [bent]);
        let again = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
        assert_eq!(volumes(&again), changed);
    }

    #[test]
    fn finishing_a_sketch_settles_the_places_after_it() {
        let mut d = Design::new_parametric();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0.0, 0.0], [2.0, 2.0])
            .unwrap();
        d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
        for x in ["3 cm", "4 cm"] {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &[x, "2 cm", "1 cm"],
                3,
            )
            .unwrap();
        }
        let moved = d
            .translate_bodies(&[1], ["9 cm", "0 cm", "0 cm"], true)
            .unwrap();
        let place = |d: &Design| match d.feature_geometry(moved).unwrap() {
            Some(FeatureGeometry::TranslateBodies { bodies, .. }) => bodies,
            _ => panic!("a translation"),
        };
        assert_eq!(place(&d), [1]);
        d.edit_sketch_entry(sketch).unwrap();
        d.set_sketch_curve_construction(sketch, 0, true).unwrap();
        d.finish_sketch().unwrap();
        assert_eq!(volumes(&d), [6.0, 8.0]);
        assert_eq!(place(&d), [0]);
    }

    #[test]
    fn an_older_feature_that_undo_brings_back_has_its_bodies() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.set_entry_suppressed(keys[0], true).unwrap();
        let moved = d
            .translate_bodies(&[1], ["9 cm", "0 cm", "0 cm"], true)
            .unwrap();
        assert!(d.delete_object(moved).unwrap());
        let mut old = older(&d);
        assert!(old.undo().unwrap());
        let key = |d: &Design, i: usize| d.timeline_item(i).unwrap().unwrap();
        let (first, second) = (key(&old, 0), key(&old, 1));
        old.set_entry_suppressed(first, false).unwrap();
        assert_eq!(old.deletion_dependents(&[second]).unwrap(), []);
    }

    #[test]
    fn an_older_feature_edited_with_the_timeline_rolled_back_has_its_bodies() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.set_entry_suppressed(keys[0], true).unwrap();
        let moved = d
            .translate_bodies(&[1], ["9 cm", "0 cm", "0 cm"], true)
            .unwrap();
        d.move_to_beginning().unwrap();
        d.begin_feature_edit(moved).unwrap();
        d.redefine_feature(&[], |d| {
            d.translate_bodies(&[1], ["7 cm", "0 cm", "0 cm"], true)
                .map(|_| ())
                .map_err(|e| e.message().to_owned())
        })
        .unwrap();
        d.move_to_end().unwrap();
        assert!(d.delete_object(moved).unwrap());
        let mut old = older(&d);
        assert!(old.undo().unwrap());
        let key = |d: &Design, i: usize| d.timeline_item(i).unwrap().unwrap();
        let (first, second) = (key(&old, 0), key(&old, 1));
        old.set_entry_name(second, "Other").unwrap();
        old.set_entry_suppressed(first, false).unwrap();
        assert_eq!(old.deletion_dependents(&[second]).unwrap(), []);
        let right = |d: &Design, i: usize| d.solid_bodies()[i].bounding_box().max.x;
        assert!(right(&old, 2) > 8.0 && right(&old, 1) < 4.0);
    }

    #[test]
    fn a_design_made_direct_opens_as_it_was_saved() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.set_entry_suppressed(keys[0], true).unwrap();
        d.add_shell(1, &[], "1 mm").unwrap();
        d.set_entry_suppressed(keys[0], false).unwrap();
        d.set_design_type(crate::DesignType::Direct).unwrap();
        // Without the record the shell was made on the second body by then.
        let mut journal = d.history().to_vec();
        for t in &mut journal {
            t.ops.retain(|op| !matches!(op, Op::BodiesGiven { .. }));
        }
        let saved = Design::from_history(*d.seed(), journal).unwrap();
        assert!(volumes(&saved)[1] < 6.0);
        let old = older(&d);
        assert_eq!(volumes(&old), volumes(&saved));
        assert_eq!(old.history(), saved.history());
    }

    #[test]
    fn an_older_timeline_that_undo_brings_back_has_its_bodies() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.set_entry_suppressed(keys[0], true).unwrap();
        d.add_shell(1, &[], "1 mm").unwrap();
        let shelled = volumes(&d)[1];
        d.set_design_type(crate::DesignType::Direct).unwrap();
        let mut old = older(&d);
        assert_eq!(volumes(&old), volumes(&d));
        assert!(old.undo().unwrap());
        let key = |d: &Design, i: usize| d.timeline_item(i).unwrap().unwrap();
        let (first, second) = (key(&old, 0), key(&old, 1));
        old.set_entry_suppressed(first, false).unwrap();
        assert_eq!(volumes(&old), [4.0, 6.0, shelled]);
        assert_eq!(old.deletion_dependents(&[second]).unwrap(), []);
        assert!(old.undo().unwrap() && old.redo().unwrap());
        assert_eq!(volumes(&old), [4.0, 6.0, shelled]);
    }

    #[test]
    fn undo_and_redo_in_an_older_history_give_what_was_saved() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.set_entry_suppressed(keys[0], true).unwrap();
        d.add_shell(1, &[], "1 mm").unwrap();
        d.set_entry_suppressed(keys[0], false).unwrap();
        d.set_design_type(crate::DesignType::Direct).unwrap();
        // Saved with the shell on the body at its place, whichever it was made on.
        let saved = volumes(&older(&d));
        assert!(saved[1] < 6.0);
        let history = older(&d).history().to_vec();
        for steps in 1..=5 {
            let mut old = older(&d);
            for _ in 0..steps {
                assert!(old.undo().unwrap());
            }
            for _ in 0..steps {
                assert!(old.redo().unwrap());
            }
            assert_eq!(volumes(&old), saved);
            assert_eq!(old.history(), history);
        }
        let mut old = older(&d);
        // A feature keeps the body it is seen on from the first change.
        assert!(old.undo().unwrap());
        let first = old.timeline_item(0).unwrap().unwrap();
        old.set_entry_suppressed(first, true).unwrap();
        assert_eq!(volumes(&old), [saved[1], 8.0]);
    }

    #[test]
    fn an_older_design_rolled_back_keeps_the_bodies_of_later_features() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.add_shell(1, &[], "1 mm").unwrap();
        let shelled = volumes(&d)[1];
        d.set_marker_position(2).unwrap();
        let mut old = older(&d);
        let first = old.timeline_item(0).unwrap().unwrap();
        old.set_entry_suppressed(first, true).unwrap();
        old.move_to_end().unwrap();
        assert_eq!(volumes(&old), [shelled, 8.0]);
        assert_eq!(old.timeline_count().unwrap(), keys.len() + 1);
    }

    #[test]
    fn an_older_remove_that_misses_a_body_still_knows_it() {
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0.0, 0.0], [1.0, 1.0])
            .unwrap();
        d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
        d.add_remove_bodies(&[1, 3]).unwrap();
        d.set_sketch_curve_construction(sketch, 0, true).unwrap();
        let mut old = older(&d);
        assert_eq!(volumes(&old), [4.0, 8.0]);
        let first = old.timeline_item(0).unwrap().unwrap();
        assert_eq!(old.deletion_dependents(&[first]).unwrap(), []);
        assert!(old.delete_object(first).unwrap());
        assert_eq!(volumes(&old), [8.0]);
        // the rectangle comes back, and its body is still one of those removed
        let sketch = old.timeline_item(2).unwrap().unwrap();
        old.set_sketch_curve_construction(sketch, 0, false).unwrap();
        assert_eq!(volumes(&old), [8.0]);
        assert_eq!(keys.len(), 3);
    }

    /// Four bodies, the first and the last of rectangles, with the second and the last moved;
    /// then neither rectangle is there, so the move has the third at its first place.
    fn moved_then_unbuilt() -> Design {
        let mut d = Design::new_parametric();
        let rectangle = |d: &mut Design, x: f64| {
            let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_two_point_rectangle(sketch, [x, 0.0], [x + 1.0, 1.0])
                .unwrap();
            d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
            sketch
        };
        let first = rectangle(&mut d, 0.0);
        for x in ["3 cm", "4 cm"] {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &[x, "2 cm", "1 cm"],
                3,
            )
            .unwrap();
        }
        let last = rectangle(&mut d, 20.0);
        d.translate_bodies(&[1, 3], ["9 cm", "0 cm", "0 cm"], true)
            .unwrap();
        for sketch in [first, last] {
            d.set_sketch_curve_construction(sketch, 0, true).unwrap();
        }
        older(&d)
    }

    #[test]
    fn an_older_move_that_misses_a_body_does_not_go_with_another() {
        let key = |d: &Design, i: usize| d.timeline_item(i).unwrap().unwrap();
        let mut old = moved_then_unbuilt();
        let history = old.history().to_vec();
        let (second, third, moved) = (key(&old, 2), key(&old, 3), key(&old, 6));
        assert_eq!(old.deletion_dependents(&[third]).unwrap(), []);
        assert_eq!(old.deletion_dependents(&[second]).unwrap(), [moved]);
        // asking changes nothing
        assert_eq!(old.history(), history);
        assert!(old.delete_object(third).unwrap());
        assert_eq!(key(&old, 5), moved);
        assert_eq!(volumes(&old), [6.0]);
        // with the last body back the move has both of those it was given
        let last = key(&old, 3);
        old.set_sketch_curve_construction(last, 0, false).unwrap();
        let right = |d: &Design| {
            let bodies = d.solid_bodies();
            bodies
                .iter()
                .map(|b| b.bounding_box().max.x)
                .collect::<Vec<_>>()
        };
        assert_eq!(volumes(&old), [6.0, 1.0]);
        assert!(right(&old)[0] > 8.0 && right(&old)[1] > 29.0);
        let again = Design::from_history(*old.seed(), old.history().to_vec()).unwrap();
        assert_eq!(right(&again), right(&old));
        assert!(old.undo().unwrap() && old.undo().unwrap());
        assert_eq!(old.history(), history);
    }

    #[test]
    fn an_older_split_that_misses_its_body_is_not_taken_for_one_of_another() {
        let (mut d, _) = boxes(&["2 cm", "3 cm", "4 cm"]);
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0.0, 0.0], [1.0, 1.0])
            .unwrap();
        d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
        d.add_split_body(3, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0])
            .unwrap();
        d.set_sketch_curve_construction(sketch, 0, true).unwrap();
        let mut old = older(&d);
        for key in old.solid_body_keys().into_values().collect::<Vec<_>>() {
            assert!(!old.bodies_are_split(&[key]).unwrap());
        }
    }

    #[test]
    fn configuration_rules_follow_a_deletion_once() {
        use crate::configurations::rules::manager::ModifyInput;
        use crate::configurations::rules::model::{
            ColumnBlock, Condition, GetOperator, IfBlock, Rule, RuleValue, SetOperator, Statement,
        };
        // the first body is the one deleted, the second only has something be recorded
        let (mut d, keys) = boxes(&["2 cm", "3 cm", "4 cm"]);
        d.translate_bodies(&[1], ["9 cm", "0 cm", "0 cm"], true)
            .unwrap();
        let top = d.create_configured_design().unwrap();
        let mut columns = vec![{
            let width = d.entry_parameters(keys[0])[0];
            let column = d.add_config_parameter_column(&top, width).unwrap();
            d.config_column_id(&column).unwrap()
        }];
        for name in ["stock", "width", "depth"] {
            let one = crate::types::ValueInput::Expression("10 mm".into());
            let value = d.add_user_parameter(name, &one, "mm", "").unwrap();
            let column = d.add_config_parameter_column(&top, value).unwrap();
            columns.push(d.config_column_id(&column).unwrap());
        }
        let block = |column: usize, value: f64| ColumnBlock {
            block_id: String::new(),
            column_id: columns[column].clone(),
            op_code: String::new(),
            value: Some(RuleValue::Number(value)),
        };
        let set = |column| {
            let mut b = block(column, 2.0);
            b.set_set_operator(SetOperator::Equals);
            Statement::Set(b)
        };
        let when = |column, value, then| {
            let mut b = block(column, value);
            b.set_get_operator(GetOperator::GreaterThan);
            Statement::If(Box::new(IfBlock {
                condition: Some(Condition::Get(b)),
                then_blocks: vec![then],
                ..IfBlock::default()
            }))
        };
        // Each waits for the one after it, so every run takes one step: c after b after a,
        // and b only while the first body is there.
        let bodies = [
            when(2, 1.5, set(3)),
            when(1, 1.5, when(0, 0.5, set(2))),
            set(1),
        ];
        let mut input = ModifyInput::create();
        input.rules = (bodies.into_iter())
            .map(|body| {
                let mut rule = Rule::create();
                rule.body = vec![body];
                rule
            })
            .collect();
        d.modify_config_rules(&input).unwrap();
        let now = |d: &Design| -> Vec<f64> {
            (["stock", "width", "depth"].into_iter())
                .map(|name| d.user_parameter_by_name(Some(name)).unwrap().unwrap())
                .map(|v| (d.parameter_value(v).unwrap() * 10.0).round() / 10.0)
                .collect()
        };
        assert_eq!(now(&d), [2.0, 1.0, 1.0]);
        for mut old in [older(&d), d] {
            let history = old.history().to_vec();
            let first = old.timeline_item(0).unwrap().unwrap();
            let last = old.timeline_item(2).unwrap().unwrap();
            assert_eq!(old.deletion_dependents(&[first]).unwrap(), []);
            assert_eq!(old.history(), history);
            assert!(old.delete_object(first).unwrap());
            assert_eq!(now(&old), [2.0, 1.0, 1.0]);
            assert!(old.undo().unwrap());
            assert_eq!(old.history(), history);
            // and a deletion does run them, once
            assert!(old.delete_object(last).unwrap());
            assert_eq!(now(&old), [2.0, 2.0, 1.0]);
            assert!(old.undo().unwrap());
            let (first, last) = (
                old.timeline_item(0).unwrap().unwrap(),
                old.timeline_item(2).unwrap().unwrap(),
            );
            old.as_one_change("both", |d| {
                assert!(d.delete_object(last)?);
                d.delete_object(first)
            })
            .unwrap();
            assert_eq!(now(&old), [2.0, 1.0, 1.0]);
            assert!(old.undo().unwrap());
            assert_eq!(old.history(), history);
        }
    }
}
