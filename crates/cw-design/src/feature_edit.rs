//! Editing what the timeline already holds: an open sketch and a feature being edited.
//!
//! Opening a sketch rolls the timeline so that the sketch is its last live entry, and
//! notes which entry was the last live one before; closing the sketch rolls back to that
//! entry, so everything after the sketch computes from its new content. Both are history
//! operations: undo leaves a sketch just opened, and returns to one just finished.
//!
//! Editing a feature rolls the timeline to just before it, so the inputs it was made from
//! are there to pick from. The new inputs replace the old ones on the same entry through
//! the calls that create the feature: while [`Design::redefine_feature`] runs, the
//! operations that would add a feature change the edited one. The whole edit is one undo
//! step, and a cancelled edit leaves no trace.

use serde::{Deserialize, Serialize};

use crate::construction::record::ConstructionOp;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{BodyPattern, FeatureGeometry};
use crate::journal::{BulbTarget, Op};
use crate::sketch_geometry::SketchOp;
use crate::state::{EntryData, State};
use crate::types::{ComponentKey, EntryKey};

/// A sketch open for editing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct OpenSketch {
    /// The sketch entry index.
    pub(crate) sketch: u64,
    /// The last live entry before the sketch opened, when the timeline rolled.
    pub(crate) resume: Option<u64>,
}

/// A feature edit in progress.
#[derive(Clone, Debug)]
pub(crate) struct FeatureEdit {
    /// The feature entry index.
    entry: u64,
    /// The last live entry before the edit.
    resume: Option<u64>,
    /// The active occurrence path before the edit, when the feature belongs to another
    /// component.
    active: Option<Vec<u64>>,
    /// The sketches shown for the edit.
    shown: Vec<u64>,
    /// Whether new feature operations go to the edited feature.
    redirect: bool,
    /// The parameters the edit leaves as they are: role and expression.
    kept: Vec<(String, String)>,
    /// Whether the edit leaves the geometry the feature was given as it is.
    same_places: bool,
}

impl FeatureGeometry {
    /// Takes the plane of `old` as it is written there when it is this one: a dialog gives
    /// a plane back with a unit normal.
    fn keep_plane(&mut self, old: &Self) {
        fn plane(g: &mut FeatureGeometry) -> Option<(&mut [f64; 3], &mut [f64; 3])> {
            match g {
                FeatureGeometry::SplitBody { origin, normal, .. }
                | FeatureGeometry::Mirror { origin, normal, .. }
                | FeatureGeometry::BodyPattern {
                    layout: BodyPattern::Reflection { origin, normal, .. },
                    ..
                } => Some((origin, normal)),
                _ => None,
            }
        }
        let unit = |v: &[f64; 3]| {
            let l = v.iter().map(|c| c * c).sum::<f64>().sqrt();
            v.map(|c| c / l)
        };
        let close = |a: &[f64; 3], b: &[f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9);
        let mut old = old.clone();
        if let (Some((o, n)), Some((p, m))) = (plane(self), plane(&mut old))
            && close(o, p)
            && close(&unit(n), &unit(m))
        {
            (*o, *n) = (*p, *m);
        }
    }

    /// Takes the points, planes and directions of `old`, the same feature before an edit
    /// that did not select others.
    pub(crate) fn keep_places(&mut self, old: &Self) {
        match (self, old) {
            (
                Self::Hole {
                    point,
                    direction,
                    face,
                },
                Self::Hole {
                    point: p,
                    direction: d,
                    face: f,
                },
            ) => (*point, *direction, *face) = (*p, *d, *f),
            (Self::Primitive { plane, .. }, Self::Primitive { plane: p, .. }) => *plane = *p,
            (
                Self::SplitBody { origin, normal, .. },
                Self::SplitBody {
                    origin: o,
                    normal: n,
                    ..
                },
            )
            | (
                Self::Mirror { origin, normal, .. },
                Self::Mirror {
                    origin: o,
                    normal: n,
                    ..
                },
            )
            | (
                Self::PlaneSplit { origin, normal, .. },
                Self::PlaneSplit {
                    origin: o,
                    normal: n,
                    ..
                },
            )
            | (
                Self::Revolve {
                    origin,
                    axis: normal,
                    ..
                },
                Self::Revolve {
                    origin: o, axis: n, ..
                },
            )
            | (
                Self::CircularPattern {
                    origin,
                    axis: normal,
                    ..
                },
                Self::CircularPattern {
                    origin: o, axis: n, ..
                },
            )
            | (
                Self::AxisMove {
                    origin,
                    axis: normal,
                    ..
                },
                Self::AxisMove {
                    origin: o, axis: n, ..
                },
            ) => (*origin, *normal) = (*o, *n),
            (Self::ScaleBodies { origin, .. }, Self::ScaleBodies { origin: o, .. }) => {
                *origin = *o;
            }
            (
                Self::RectangularPattern { directions, .. },
                Self::RectangularPattern { directions: d, .. },
            ) => *directions = *d,
            (Self::BodyPattern { layout, .. }, Self::BodyPattern { layout: old, .. }) => {
                match (layout, old) {
                    (
                        BodyPattern::Circular { origin, axis, .. },
                        BodyPattern::Circular {
                            origin: o, axis: a, ..
                        },
                    ) => (*origin, *axis) = (*o, *a),
                    (
                        BodyPattern::Rectangular { directions, .. },
                        BodyPattern::Rectangular { directions: d, .. },
                    ) => *directions = *d,
                    (
                        BodyPattern::Reflection { origin, normal, .. },
                        BodyPattern::Reflection {
                            origin: o,
                            normal: n,
                            ..
                        },
                    ) => (*origin, *normal) = (*o, *n),
                    _ => {}
                }
            }
            // The fields show a transform to rounding: one that is still the same stays.
            (Self::MoveBodies { matrix, .. }, Self::MoveBodies { matrix: m, .. })
                if matrix.iter().zip(m).all(|(a, b)| (a - b).abs() < 1e-9) =>
            {
                *matrix = *m;
            }
            _ => {}
        }
    }
}

impl State {
    /// The last entry before the marker.
    fn last_live(&self) -> Option<u64> {
        self.entries
            .get(self.marker.checked_sub(1)?)
            .map(|e| e.index)
    }

    /// The marker just after an entry, or at the beginning for none.
    fn marker_after(&self, entry: Option<u64>) -> usize {
        entry.and_then(|i| self.pos(i)).map_or(0, |at| at + 1)
    }

    /// Opens a sketch: it becomes the last live entry.
    pub(crate) fn open_sketch(&mut self, sketch: u64) -> DesignResult<()> {
        let at = self
            .pos(sketch)
            .filter(|_| self.sketches.sketches.contains_key(&sketch))
            .ok_or_else(|| DesignError::bad_call("the sketch no longer exists"))?;
        let resume = self.last_live().filter(|last| *last != sketch);
        self.marker = at + 1;
        self.sync_component_marker();
        self.open_sketch = Some(OpenSketch { sketch, resume });
        Ok(())
    }

    /// Closes the open sketch: the timeline rolls back to where it was.
    pub(crate) fn close_sketch(&mut self) -> DesignResult<()> {
        let Some(open) = self.open_sketch.take() else {
            return Err(DesignError::bad_call("no sketch is open"));
        };
        if let Some(at) = open.resume.and_then(|i| self.pos(i)) {
            self.marker = at + 1;
            self.sync_component_marker();
        }
        Ok(())
    }

    /// An occurrence path (relative to the root) that places a component.
    pub(crate) fn path_to_component(&self, component: u64) -> Option<Vec<u64>> {
        let mut path = Vec::new();
        let mut at = component;
        while at != crate::components::ROOT {
            let (index, o) = self
                .occurrences
                .iter()
                .find(|(i, o)| o.component == at && self.occurrence_live(**i))?;
            if path.contains(index) {
                return None;
            }
            path.push(*index);
            at = o.parent;
        }
        path.reverse();
        Some(path)
    }
}

impl Design {
    /// The sketch open for editing.
    #[must_use]
    pub fn open_sketch(&self) -> Option<EntryKey> {
        let open = self.state.open_sketch?;
        self.state.pos(open.sketch)?;
        Some(self.state.entry_key(open.sketch))
    }

    /// Opens a sketch for editing (one undo step): the timeline rolls so that the sketch is
    /// its last live entry. A sketch already open is finished first.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane or a suppressed sketch.
    pub fn edit_sketch_entry(&mut self, sketch: EntryKey) -> DesignResult<()> {
        api(|| {
            let index = self.entry_index(sketch)?;
            if self.open_sketch() == Some(sketch) {
                return Ok(());
            }
            let usable = self.state.sketches.sketches.contains_key(&index)
                && self.state.entry(index).is_some_and(|e| !e.suppressed);
            if !usable {
                return Err(DesignError::bad_call("the sketch cannot be edited"));
            }
            let mut ops = Vec::new();
            if self.state.open_sketch.is_some() {
                ops.push(Op::Sketch(SketchOp::Close));
            }
            ops.push(Op::Sketch(SketchOp::Open { sketch: index }));
            self.commit("edit sketch", true, ops)
        })
    }

    /// Finishes the open sketch (one undo step): the timeline rolls to where it was, and
    /// what follows the sketch computes. False when no sketch is open.
    ///
    /// # Errors
    /// Code 2 when the history does not replay.
    pub fn finish_sketch(&mut self) -> DesignResult<bool> {
        api(|| {
            if self.state.open_sketch.is_none() {
                return Ok(false);
            }
            self.commit("finish sketch", true, vec![Op::Sketch(SketchOp::Close)])?;
            Ok(true)
        })
    }

    /// The feature being edited.
    #[must_use]
    pub fn edited_feature(&self) -> Option<EntryKey> {
        self.feature_edit
            .as_ref()
            .map(|e| self.state.entry_key(e.entry))
    }

    /// Starts editing a feature: the timeline rolls to just before it, its component
    /// becomes the active one and the sketches it uses show. The edit ends with
    /// [`Self::redefine_feature`] or [`Self::cancel_feature_edit`].
    ///
    /// # Errors
    /// Code 3 in a direct design, for a stale handle, an entry that is neither a feature nor
    /// a construction plane, axis or point, a suppressed one, or while another edit or an open sketch is active.
    pub fn begin_feature_edit(&mut self, feature: EntryKey) -> DesignResult<()> {
        api(|| {
            self.timeline_check()?;
            let entry = self.entry_index(feature)?;
            let Some(e) = self.state.entry(entry) else {
                return Err(DesignError::bad_call("the feature no longer exists"));
            };
            if !matches!(
                e.data,
                EntryData::Feature { .. } | EntryData::Construction { .. }
            ) {
                return Err(DesignError::bad_call("the entry is not a feature"));
            }
            if e.suppressed {
                return Err(DesignError::bad_call("the object is suppressed"));
            }
            if self.feature_edit.is_some() || self.state.open_sketch.is_some() {
                return Err(DesignError::bad_call("another edit is in progress"));
            }
            let component = e.component;
            let at = self
                .state
                .pos(entry)
                .ok_or_else(|| DesignError::bad_call("the feature no longer exists"))?;
            let mut shown: Vec<u64> = self
                .state
                .feature_geometry
                .get(&entry)
                .map(|g| g.section_sketches().into_iter().collect())
                .unwrap_or_default();
            if let Some(p) = self.state.sketches.profile_inputs.get(&entry) {
                shown.push(p.sketch);
            }
            shown.retain(|s| {
                matches!(
                    self.state.entry(*s).map(|e| &e.data),
                    Some(EntryData::Sketch {
                        light_bulb: false,
                        ..
                    })
                )
            });
            let mut ops = vec![Op::SetMarker(at)];
            let mut active = None;
            if self.state.active_component() != component {
                let path = self.state.path_to_component(component).ok_or_else(|| {
                    DesignError::bad_call("the feature's component is not placed")
                })?;
                active = Some(self.state.active.clone());
                ops.push(Op::Activate(path));
            }
            if !shown.is_empty() {
                ops.push(Op::SetLightBulbs(
                    shown
                        .iter()
                        .map(|s| (BulbTarget::Sketch(*s), true))
                        .collect(),
                ));
            }
            let resume = self.state.last_live();
            let label = format!("Edit Feature {}", self.entry_name(feature)?);
            self.begin_transaction(&label);
            if let Err(e) = self.commit(&label, true, ops) {
                self.abort_transaction()?;
                return Err(e);
            }
            self.feature_edit = Some(FeatureEdit {
                entry,
                resume,
                active,
                shown,
                redirect: false,
                kept: Vec::new(),
                same_places: false,
            });
            Ok(())
        })
    }

    /// Runs `make`, the call that creates a feature from its inputs. While a feature is
    /// being edited the inputs go to that feature: on success the timeline rolls to where
    /// it was and the edit ends as one undo step; on failure the feature is as it was and
    /// the edit goes on. Without an edit in progress `make` simply runs. The parameters
    /// with a role in `keep` are not among the inputs `make` was given: they keep the
    /// expressions they have.
    ///
    /// # Errors
    /// What `make` returns, or the text of a failure to change the feature.
    pub fn redefine_feature(
        &mut self,
        keep: &[String],
        make: impl FnOnce(&mut Self) -> Result<(), String>,
    ) -> Result<(), String> {
        let Some(feature) = self.edited_feature() else {
            return make(self);
        };
        let kept = self
            .feature_expressions(feature)
            .into_iter()
            .filter(|(role, _)| keep.contains(role))
            .collect();
        if let Some(edit) = self.feature_edit.as_mut() {
            edit.redirect = true;
            edit.kept = kept;
        }
        let text = |e: DesignError| e.message().to_owned();
        self.begin_transaction("");
        let made = make(self);
        let changed = self.feature_edit.as_mut().is_some_and(|e| {
            let changed = !e.redirect;
            e.redirect = false;
            changed
        });
        let made = made.and_then(|()| {
            if !changed {
                return Err("the inputs do not change this feature".to_owned());
            }
            // A plane, axis or point that its new inputs do not define is refused, as a
            // new one is.
            let refused = matches!(
                self.entry_kind(feature),
                Some(crate::types::EntryKind::Construction(_))
            ) && self.health_state(feature)
                == Ok(crate::types::HealthState::ErrorFeatureHealthState);
            if refused {
                return Err(self.error_or_warning_message(feature).unwrap_or_default());
            }
            Ok(())
        });
        if let Err(message) = made {
            self.abort_transaction().map_err(text)?;
            return Err(message);
        }
        let Some(edit) = self.feature_edit.take() else {
            return Err("the edit has ended".to_owned());
        };
        // A feature that was the last live one stays it, with what the edit added after it.
        let mut ops = Vec::new();
        if edit.resume != Some(edit.entry) {
            ops.push(Op::SetMarker(self.state.marker_after(edit.resume)));
        }
        if !edit.shown.is_empty() {
            ops.push(Op::SetLightBulbs(
                edit.shown
                    .iter()
                    .map(|s| (BulbTarget::Sketch(*s), false))
                    .collect(),
            ));
        }
        if let Some(path) = &edit.active {
            ops.push(Op::Activate(path.clone()));
        }
        if let Err(e) = self.commit("", true, ops) {
            self.abort_transaction().map_err(text)?;
            self.feature_edit = Some(edit);
            return Err(text(e));
        }
        self.commit_transaction();
        self.commit_transaction();
        Ok(())
    }

    /// Says whether the selections of the feature being edited are the ones it had. Then the
    /// points, planes and directions it was given stay as they were stored; what was read
    /// from the selections for the dialog is where the model has them now.
    pub fn keep_feature_places(&mut self, same: bool) {
        if let Some(edit) = self.feature_edit.as_mut() {
            edit.same_places = same;
        }
    }

    /// Ends the feature edit and leaves the design as it was before it. False when no
    /// feature is being edited.
    ///
    /// # Errors
    /// Code 2 when the history does not replay.
    pub fn cancel_feature_edit(&mut self) -> DesignResult<bool> {
        if self.feature_edit.take().is_none() {
            return Ok(false);
        }
        self.abort_transaction()
    }

    /// While a feature is being redefined, the operations that would add a feature,
    /// written for the edited one; they leave the marker just after it, where a new
    /// feature leaves it.
    pub(crate) fn redirected(&mut self, ops: Vec<Op>) -> DesignResult<Vec<Op>> {
        let Some(edit) = self.feature_edit.as_mut().filter(|e| e.redirect) else {
            return Ok(ops);
        };
        let construction = |o: &Op| matches!(o, Op::Construction(ConstructionOp::Add(_)));
        if !ops
            .iter()
            .any(|o| matches!(o, Op::AddFeature { .. }) || construction(o))
        {
            return Ok(ops);
        }
        let entry = edit.entry;
        let same_places = edit.same_places;
        edit.redirect = false;
        let mut kept = std::mem::take(&mut edit.kept);
        let known = |i: u64| self.state.entry(i).is_some();
        let own = |i: u64| if known(i) { i } else { entry };
        let mut geometry = ops.iter().find_map(|o| match o {
            Op::AttachGeometry(g) => Some(g.clone()),
            _ => None,
        });
        if let Some(new) = &mut geometry
            && let Some(old) = self.state.feature_geometry.get(&entry)
        {
            if same_places {
                new.keep_places(old);
            } else {
                new.keep_plane(old);
            }
        }
        let mut out = Vec::with_capacity(ops.len() + 1);
        for op in ops {
            out.push(match op {
                Op::AddFeature {
                    class,
                    roles,
                    expressions,
                } => {
                    let mut dimensions: Vec<(String, String)> =
                        roles.into_iter().zip(expressions).collect();
                    for (role, expression) in &mut dimensions {
                        if let Some(i) = kept.iter().position(|(r, _)| r == role) {
                            *expression = kept.remove(i).1;
                        }
                    }
                    dimensions.append(&mut kept);
                    Op::RedefineFeature {
                        entry,
                        class,
                        dimensions,
                        spec: geometry.clone(),
                    }
                }
                Op::Construction(ConstructionOp::Add(add)) => {
                    Op::Construction(ConstructionOp::Redefine {
                        index: entry,
                        definition: Box::new(add.definition),
                    })
                }
                Op::AttachGeometry(_) => continue,
                Op::AddDependency {
                    supplier,
                    consumer,
                    bits,
                } => Op::AddDependency {
                    supplier,
                    consumer: own(consumer),
                    bits,
                },
                Op::Sketch(SketchOp::ProfileInput {
                    feature,
                    sketch,
                    profile,
                    operation,
                }) => Op::Sketch(SketchOp::ProfileInput {
                    feature: own(feature),
                    sketch,
                    profile,
                    operation,
                }),
                Op::Blend(crate::blends::BlendOp::Define { feature, def }) => {
                    Op::Blend(crate::blends::BlendOp::Define {
                        feature: own(feature),
                        def,
                    })
                }
                other => other,
            });
        }
        let at = self
            .state
            .pos(entry)
            .ok_or_else(|| DesignError::internal("the edited feature is gone"))?;
        out.push(Op::SetMarker(at + 1));
        Ok(out)
    }

    /// The parameters of a feature, in creation order: the role and the expression as
    /// typed.
    #[must_use]
    pub fn feature_expressions(&self, feature: EntryKey) -> Vec<(String, String)> {
        self.entry_parameters(feature)
            .into_iter()
            .filter_map(|p| {
                Some((
                    self.parameter_role(p).ok()??,
                    self.parameter_expression(p).ok()?,
                ))
            })
            .collect()
    }

    /// The component a timeline entry belongs to.
    ///
    /// # Errors
    /// Code 3 for a stale handle.
    pub fn entry_component(&self, entry: EntryKey) -> DesignResult<ComponentKey> {
        api(|| {
            let index = self.entry_index(entry)?;
            self.state
                .entry(index)
                .map(|e| self.component_key(e.component))
                .ok_or_else(|| DesignError::bad_call("the entry no longer exists"))
        })
    }

    /// The handle of the timeline entry with an index a feature's geometry names.
    #[must_use]
    pub fn entry_at_index(&self, index: u64) -> Option<EntryKey> {
        self.state.entry(index).map(|_| self.state.entry_key(index))
    }

    /// The construction plane, axis or point a timeline entry makes.
    #[must_use]
    pub fn construction_of_entry(
        &self,
        entry: EntryKey,
    ) -> Option<crate::construction::ConstructionKey> {
        let index = self.entry_index(entry).ok()?;
        match self.state.entry(index)?.data {
            EntryData::Construction { kind } => {
                Some(self.construction_key(kind, crate::construction::entity::Target::User(index)))
            }
            _ => None,
        }
    }

    /// The indexes in [`Self::solid_bodies`] of a component's bodies, in the order a
    /// feature's geometry numbers them.
    #[must_use]
    pub fn component_body_slots(&self, component: ComponentKey) -> Vec<usize> {
        self.solid_body_components()
            .into_iter()
            .enumerate()
            .filter(|(_, c)| *c == component)
            .map(|(i, _)| i)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NewDesignOptions;
    use crate::geometry::{BodyOperation, PrimitiveShape, SketchPlane};

    fn volumes(d: &Design) -> Vec<f64> {
        d.solid_bodies()
            .iter()
            .map(|b| b.volume(1e-6).unwrap())
            .collect()
    }

    /// A 2 x 2 x 1 block, and a hole in its top as the second feature.
    fn block() -> (Design, EntryKey, EntryKey, EntryKey) {
        let mut d = Design::new(NewDesignOptions::default());
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [2., 2.])
            .unwrap();
        let extrude = d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
        let hole = d
            .add_hole([1., 1., 1.], [0., 0., -1.], "0.5 cm", "1 cm")
            .unwrap();
        (d, sketch, extrude, hole)
    }

    #[test]
    fn an_open_sketch_is_the_last_live_entry_until_it_finishes() {
        let (mut d, sketch, extrude, hole) = block();
        let before = volumes(&d)[0];
        d.edit_sketch_entry(sketch).unwrap();
        assert_eq!(d.open_sketch(), Some(sketch));
        assert!(!d.is_rolled_back(sketch).unwrap());
        assert!(d.is_rolled_back(extrude).unwrap() && d.is_rolled_back(hole).unwrap());
        assert!(d.solid_bodies().is_empty());
        d.add_sketch_two_point_rectangle(sketch, [5., 5.], [6., 6.])
            .unwrap();
        d.add_extrude_simple(sketch, 1, "1 cm", 3).unwrap();
        assert!(d.finish_sketch().unwrap());
        assert_eq!(d.open_sketch(), None);
        assert!(!d.is_rolled_back(hole).unwrap());
        assert_eq!(volumes(&d).len(), 2);
        // Undoing the finish opens the sketch again, undoing the opening leaves it.
        assert!(d.undo().unwrap());
        assert_eq!(d.open_sketch(), Some(sketch));
        assert!(d.undo().unwrap());
        assert!(d.undo().unwrap());
        assert!(d.undo().unwrap());
        assert_eq!(d.open_sketch(), None);
        assert!((volumes(&d)[0] - before).abs() < 1e-9);
        assert!(d.redo().unwrap());
        assert_eq!(d.open_sketch(), Some(sketch));
    }

    #[test]
    fn finishing_returns_to_an_earlier_marker() {
        let (mut d, sketch, extrude, hole) = block();
        d.roll_to(hole, true).unwrap();
        d.edit_sketch_entry(sketch).unwrap();
        d.finish_sketch().unwrap();
        assert!(!d.is_rolled_back(extrude).unwrap());
        assert!(d.is_rolled_back(hole).unwrap());
        assert!(!d.finish_sketch().unwrap());
    }

    #[test]
    fn an_edited_feature_keeps_its_entry_parameter_names_and_followers() {
        let (mut d, sketch, extrude, hole) = block();
        let name = d.parameter_name(d.entry_parameters(extrude)[0]).unwrap();
        let steps = d.undo_labels().len();
        d.begin_feature_edit(extrude).unwrap();
        assert_eq!(d.edited_feature(), Some(extrude));
        assert!(d.solid_bodies().is_empty());
        d.redefine_feature(&[], |d| {
            d.add_extrude_simple(sketch, 0, "30 mm", 3)
                .map(drop)
                .map_err(|e| e.message().to_owned())
        })
        .unwrap();
        assert_eq!(d.edited_feature(), None);
        assert_eq!(d.undo_labels().len(), steps + 1);
        assert_eq!(d.entries().len(), 3);
        assert!(!d.is_rolled_back(hole).unwrap());
        let p = d.entry_parameters(extrude);
        assert_eq!(d.parameter_name(p[0]).unwrap(), name);
        assert_eq!(d.parameter_expression(p[0]).unwrap(), "30 mm");
        assert!((d.solid_bodies()[0].bounding_box().max.z - 3.).abs() < 1e-9);
        let loaded = Design::from_history(*d.seed(), d.history().to_vec()).unwrap();
        assert_eq!(volumes(&loaded), volumes(&d));
        assert!(d.undo().unwrap());
        assert!((d.solid_bodies()[0].bounding_box().max.z - 1.).abs() < 1e-9);
        assert!(d.redo().unwrap());
        assert!((d.solid_bodies()[0].bounding_box().max.z - 3.).abs() < 1e-9);
    }

    #[test]
    fn a_failed_or_cancelled_edit_leaves_the_feature_alone() {
        let (mut d, _, extrude, hole) = block();
        let before = volumes(&d);
        let history = d.history().to_vec();
        d.begin_feature_edit(hole).unwrap();
        assert!(d.begin_feature_edit(extrude).is_err());
        assert!(d.undo().is_err());
        let failed = d.redefine_feature(&[], |d| {
            d.add_hole([1., 1., 1.], [0., 0., 0.], "1 cm", "1 cm")
                .map(drop)
                .map_err(|e| e.message().to_owned())
        });
        assert!(failed.is_err());
        // Another kind of feature cannot take its place.
        assert!(
            d.redefine_feature(&[], |d| {
                d.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["1 cm"], 3)
                    .map(drop)
                    .map_err(|e| e.message().to_owned())
            })
            .is_err()
        );
        assert_eq!(d.edited_feature(), Some(hole));
        assert!(d.cancel_feature_edit().unwrap());
        assert_eq!(d.history(), history.as_slice());
        assert_eq!(volumes(&d), before);
    }

    #[test]
    fn edge_sets_that_share_a_role_keep_their_own_sizes() {
        let mut d = Design::new(NewDesignOptions::default());
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["4 cm", "4 cm", "4 cm"],
            3,
        )
        .unwrap();
        let set = |slots: &[(usize, usize)], size: &str| crate::EdgeGroup {
            slots: slots.to_vec(),
            size: size.to_owned(),
            tangent: true,
        };
        let solids = d.solid_bodies();
        // Two edges that share no vertex.
        let ends: Vec<_> = (0..12)
            .map(|i| crate::geometry::edge_frame(&solids[0], i).unwrap())
            .collect();
        let far = (1..12)
            .find(|i| {
                [ends[*i].start, ends[*i].end]
                    .iter()
                    .all(|p| *p != ends[0].start && *p != ends[0].end)
            })
            .unwrap();
        let blend = d
            .blend_solid_edges(
                &[set(&[(0, 0)], "2 mm"), set(&[(0, far)], "3 mm")],
                true,
                true,
            )
            .unwrap();
        d.begin_feature_edit(blend).unwrap();
        d.redefine_feature(&[], |d| {
            d.blend_solid_edges(
                &[set(&[(0, 0)], "4 mm"), set(&[(0, far)], "5 mm")],
                true,
                true,
            )
            .map(drop)
            .map_err(|e| e.message().to_owned())
        })
        .unwrap();
        let text: Vec<String> = d
            .entry_parameters(blend)
            .into_iter()
            .map(|p| d.parameter_expression(p).unwrap())
            .collect();
        assert_eq!(text, ["4 mm", "5 mm"]);
        let v = volumes(&d)[0];
        assert!((v - (64. - 4. * (0.08 + 0.125))).abs() < 1e-6, "{v}");
        // One set is left: its former neighbour's parameter goes.
        d.begin_feature_edit(blend).unwrap();
        d.redefine_feature(&[], |d| {
            d.blend_solid_edges(&[set(&[(0, 0)], "4 mm")], true, true)
                .map(drop)
                .map_err(|e| e.message().to_owned())
        })
        .unwrap();
        assert_eq!(d.entry_parameters(blend).len(), 1);
    }

    #[test]
    fn a_kept_parameter_is_not_reset_by_the_edit() {
        let (mut d, _, _, hole) = block();
        let role = |d: &Design, name: &str| {
            d.feature_expressions(hole)
                .into_iter()
                .find(|(r, _)| r == name)
                .unwrap()
                .1
        };
        let tip = d.entry_parameters(hole)[2];
        assert!(d.set_parameter_expression(tip, "90 deg").unwrap());
        let again = |d: &mut Design| {
            d.add_hole([1., 1., 1.], [0., 0., -1.], "0.4 cm", "0.5 cm")
                .map(drop)
                .map_err(|e| e.message().to_owned())
        };
        d.begin_feature_edit(hole).unwrap();
        d.redefine_feature(&["TipAngle".to_owned()], again).unwrap();
        assert_eq!(role(&d, "TipAngle"), "90 deg");
        assert_eq!(role(&d, "HoleDiameter"), "0.4 cm");
        d.begin_feature_edit(hole).unwrap();
        d.redefine_feature(&[], again).unwrap();
        assert_eq!(role(&d, "TipAngle"), "118 deg");
    }

    #[test]
    fn new_inputs_replace_the_old_dependencies() {
        let (mut d, sketch, extrude, _) = block();
        let other = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(other, [0., 0.], [1., 1.])
            .unwrap();
        // The other sketch comes later, so it is not there to pick while the edit is on.
        d.begin_feature_edit(extrude).unwrap();
        assert!(d.is_rolled_back(other).unwrap());
        d.cancel_feature_edit().unwrap();
        d.reorder(other, 0).unwrap();
        d.begin_feature_edit(extrude).unwrap();
        d.redefine_feature(&[], |d| {
            d.add_extrude_simple(other, 0, "1 cm", BodyOperation::NewBody.api_value())
                .map(drop)
                .map_err(|e| e.message().to_owned())
        })
        .unwrap();
        assert_eq!(
            d.feature_profile_input(extrude).unwrap(),
            Some((other, 0, 3))
        );
        assert!(d.delete_object(sketch).unwrap());
        assert!(!format!("{:?}", d.health_state(extrude).unwrap()).contains("Error"));
        assert_eq!(d.solid_bodies().len(), 1);
    }
}
