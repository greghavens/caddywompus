//! Local working models. The derived component is the non-undoable base of
//! an independent design. Preparation operations follow it in the journal.

use std::ops::{Deref, DerefMut};

use crate::components::ROOT;
use crate::geometry::{BodyOperation, FeatureGeometry, SolidLayer, profiles_of};
use crate::journal::{ComponentTree, CopiedChild, CopiedEntry, Op, PasteMode, Transaction};
use crate::types::IDENTITY;
use crate::{ComponentKey, Design, DesignError, DesignResult};

/// A design prepared independently of its source. Refresh explicitly with
/// [`WorkingModel::update`] after the source changes.
#[derive(Debug)]
pub struct WorkingModel {
    design: Design,
    link: Option<Link>,
}

#[derive(Clone, Debug)]
struct Link {
    key: ComponentKey,
    id: String,
    revision: u64,
    selection: Option<Vec<usize>>,
    layout: Vec<Layout>,
    components: Vec<(ComponentKey, String)>,
}

#[derive(PartialEq, Clone, Debug)]
struct Layout {
    id: String,
    features: Vec<u64>,
    bodies: usize,
}

impl Deref for WorkingModel {
    type Target = Design;
    fn deref(&self) -> &Design {
        &self.design
    }
}

impl DerefMut for WorkingModel {
    fn deref_mut(&mut self) -> &mut Design {
        &mut self.design
    }
}

impl Design {
    /// Derive a component and its children in component coordinates.
    ///
    /// # Errors
    /// Rejects stale or foreign components and uncommitted sources.
    pub fn create_working_model(&self, component: ComponentKey) -> DesignResult<WorkingModel> {
        self.derive_model(component, None)
    }

    /// Derive selected solids of one component, indexed in its own solid order.
    /// Children are excluded.
    ///
    /// # Errors
    /// Rejects empty, repeated or unknown indices and invalid sources.
    pub fn create_working_model_from_bodies(
        &self,
        component: ComponentKey,
        indices: &[usize],
    ) -> DesignResult<WorkingModel> {
        let mut selected = indices.to_vec();
        selected.sort_unstable();
        if selected.is_empty() || selected.windows(2).any(|w| w[0] == w[1]) {
            return Err(DesignError::bad_call("expected distinct bodies"));
        }
        self.derive_model(component, Some(selected))
    }

    /// Aggregate selected components of the open design, each placed at
    /// its first occurrence. The root remains the link to the open design.
    ///
    /// # Errors
    /// Rejects empty, overlapping, duplicate, unplaced or foreign sources.
    pub fn create_working_model_from_components(
        &self,
        keys: &[ComponentKey],
    ) -> DesignResult<WorkingModel> {
        committed(self)?;
        if keys.is_empty() {
            return Err(DesignError::bad_call("expected at least one component"));
        }
        let mut layout = Vec::new();
        let mut components = Vec::new();
        let mut ops = Vec::new();
        for &key in keys {
            let c = self.component_index(key)?;
            let id = self.component_id(key)?;
            let path = self
                .state
                .first_path_to(c)
                .filter(|path| !path.is_empty())
                .ok_or_else(|| DesignError::bad_call("expected a placed component"))?;
            let transform = self.occurrence_transform2(self.path_handle(path))?;
            let mut tree = self
                .state
                .component_tree(c, true, true, true, &mut |d| (d.id.clone(), d.color));
            let offset = layout.len();
            self.capture(c, &mut tree, None, &mut layout)?;
            if layout[offset..]
                .iter()
                .any(|new| layout[..offset].iter().any(|old| old.id == new.id))
            {
                return Err(DesignError::bad_call("overlapping component sources"));
            }
            components.push((key, id));
            ops.push(Op::PasteTree {
                parent: ROOT,
                transform,
                tree,
                mode: PasteMode::Embed,
            });
        }
        let mut design = Design::from_history(
            *self.seed(),
            vec![Transaction {
                label: "derive".into(),
                undoable: false,
                ops,
            }],
        )?;
        design.state.root_name.clone_from(&self.state.root_name);
        Ok(WorkingModel {
            design,
            link: Some(Link {
                key: self.root_component_key(),
                id: self.root_id(),
                revision: self.state.revision,
                selection: None,
                layout,
                components,
            }),
        })
    }

    fn derive_model(
        &self,
        key: ComponentKey,
        selection: Option<Vec<usize>>,
    ) -> DesignResult<WorkingModel> {
        committed(self)?;
        let c = self.component_index(key)?;
        let mut tree = self
            .state
            .component_tree(c, true, true, true, &mut |d| (d.id.clone(), d.color));
        if selection.is_some() {
            tree.children.clear();
        }
        let mut layout = Vec::new();
        self.capture(c, &mut tree, selection.as_deref(), &mut layout)?;
        let mut ops = vec![
            Op::SetDescription(ROOT, tree.description.clone()),
            Op::SetOpacity(ROOT, tree.opacity),
        ];
        if let Some(number) = &tree.part_number {
            ops.push(Op::SetPartNumber(ROOT, number.clone()));
        }
        ops.push(Op::PasteTree {
            parent: ROOT,
            transform: IDENTITY,
            tree,
            mode: PasteMode::IntoParent,
        });
        let mut design = Design::from_history(
            *self.seed(),
            vec![Transaction {
                label: "derive".into(),
                undoable: false,
                ops,
            }],
        )?;
        design.state.root_name = self.component_name(key)?;
        Ok(WorkingModel {
            design,
            link: Some(Link {
                key,
                id: self.component_id(key)?,
                revision: self.state.revision,
                selection,
                layout,
                components: Vec::new(),
            }),
        })
    }

    fn capture(
        &self,
        component: u64,
        tree: &mut ComponentTree,
        selected: Option<&[usize]>,
        layout: &mut Vec<Layout>,
    ) -> DesignResult<()> {
        let state = &self.state;
        let mut solids = state
            .derived_solids
            .get(&component)
            .cloned()
            .unwrap_or_default();
        // A converted direct model has no source features to replay. Capture its
        // base bodies before the local operations that consume their slots.
        if let Some(base) = state.frozen_solids().remove(&component) {
            let mut frozen = SolidLayer::default();
            for (i, body) in base.iter().enumerate() {
                let id = u64::try_from(i).map_err(|_| DesignError::bad_call("too many bodies"))?;
                let data = cw_brep::bodies_to_bytes(std::slice::from_ref(body))
                    .map_err(|e| DesignError::bad_call(e.to_string()))?;
                frozen
                    .features
                    .push((id, FeatureGeometry::ImportedBody(data), Vec::new()));
            }
            solids.layers.insert(0, frozen);
        }
        let mut layer = SolidLayer {
            selected: selected.map(<[usize]>::to_vec),
            ..SolidLayer::default()
        };
        for entry in state
            .entries
            .iter()
            .take(state.marker)
            .filter(|e| e.component == component && !e.suppressed)
        {
            let index = entry.index;
            let geometry = if let Some(g) = state.feature_geometry.get(&index) {
                state
                    .resolve_construction_inputs(g)
                    .ok_or_else(|| DesignError::bad_call("missing source construction geometry"))?
                    .into_owned()
            } else if let Some(p) = state.sketches.profile_inputs.get(&index) {
                FeatureGeometry::Extrude {
                    sketch: p.sketch,
                    profile: p.profile,
                    operation: BodyOperation::from_api(p.operation),
                }
            } else {
                continue;
            };
            let mut capture_sketch = |sketch: u64| {
                if state.entry(sketch).is_some_and(|e| !e.suppressed)
                    && !state.is_rolled_back(sketch)
                    && let Some(g) = state.sketches.sketches.get(&sketch)
                {
                    layer
                        .sketches
                        .entry(sketch)
                        .or_insert_with(|| (g.frame.into(), profiles_of(&g.sketch)));
                }
            };
            match &geometry {
                FeatureGeometry::AxisMove {
                    line: Some(pair), ..
                } => {
                    if let Some(path) = state.path_segments(&[*pair]) {
                        layer.paths.insert(index, path);
                    }
                }
                FeatureGeometry::ScaleAtPoint { sketch, point, .. } => {
                    if let Some(data) = state.drill_locations(*sketch, &[*point]) {
                        layer.drills.insert(index, data);
                    }
                }
                FeatureGeometry::SnapFit { sketch, points, .. }
                | FeatureGeometry::Boss { sketch, points, .. }
                | FeatureGeometry::SelectedBoss { sketch, points, .. }
                | FeatureGeometry::SketchHoles { sketch, points, .. } => {
                    if let Some(data) = state.drill_locations(*sketch, points) {
                        layer.drills.insert(index, data);
                    }
                }
                FeatureGeometry::Rest { sketch, .. } | FeatureGeometry::Extrude { sketch, .. } => {
                    capture_sketch(*sketch)
                }
                FeatureGeometry::Lip { path, .. } => {
                    if let Some(segments) = state.path_segments(path) {
                        layer.paths.insert(index, segments);
                    }
                }
                FeatureGeometry::Loft { .. }
                | FeatureGeometry::AlongPath { .. }
                | FeatureGeometry::Revolve { .. } => {
                    for key in geometry.section_sketches() {
                        capture_sketch(key);
                    }
                    let path = match &geometry {
                        FeatureGeometry::AlongPath { path, .. } => Some(path.as_slice()),
                        FeatureGeometry::Revolve {
                            line: Some(line), ..
                        } => Some(std::slice::from_ref(line)),
                        _ => None,
                    };
                    if let Some(segments) = path.and_then(|refs| state.path_segments(refs)) {
                        layer.paths.insert(index, segments);
                    }
                }
                _ => {}
            }
            layer
                .features
                .push((index, geometry, state.entry_parameters(index)));
        }
        let bodies = self.solid_bodies();
        let mut bounds = Vec::new();
        for (i, owner) in self.solid_body_components().iter().enumerate() {
            if owner.index == component {
                let b = bodies[i].bounding_box();
                bounds.push(CopiedEntry::Body(Some([
                    b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z,
                ])));
            }
        }
        if selected.is_some_and(|sel| sel.iter().any(|i| *i >= bounds.len())) {
            return Err(DesignError::bad_call("selected body is missing"));
        }
        layout.push(Layout {
            id: tree.id.clone(),
            features: layer.features.iter().map(|f| f.0).collect(),
            bodies: bounds.len(),
        });
        if !bounds.is_empty() {
            tree.entries = bounds
                .into_iter()
                .enumerate()
                .filter_map(|(i, b)| {
                    selected
                        .is_none_or(|s| s.binary_search(&i).is_ok())
                        .then_some(b)
                })
                .collect();
            solids.layers.push(layer);
            tree.entries.push(CopiedEntry::Solids(solids));
        }
        for (child, occ) in tree
            .children
            .iter_mut()
            .zip(state.child_occurrences(component))
        {
            if let CopiedChild::Tree { tree, .. } = child {
                self.capture(state.occurrences[&occ].component, tree, None, layout)?;
            }
        }
        Ok(())
    }
}

fn committed(d: &Design) -> DesignResult<()> {
    if d.in_transaction() {
        Err(DesignError::bad_call(
            "finish the current transaction first",
        ))
    } else {
        Ok(())
    }
}

impl WorkingModel {
    /// The original component, or none after breaking the link.
    #[must_use]
    pub fn source_component(&self) -> Option<ComponentKey> {
        self.link.as_ref().map(|l| l.key)
    }

    /// Component sources of a local aggregation, in insertion order.
    #[must_use]
    pub fn component_sources(&self) -> Vec<ComponentKey> {
        self.link
            .iter()
            .flat_map(|l| l.components.iter().map(|(key, _)| *key))
            .collect()
    }

    /// Add or remove component sources as a single change. Reacquire design
    /// handles after replacement.
    ///
    /// # Errors
    /// Requires an aggregate with no preparation operations depending on the
    /// previous layout, and a valid selection from the same design.
    pub fn set_component_sources(
        &mut self,
        source: &Design,
        keys: &[ComponentKey],
    ) -> DesignResult<()> {
        committed(self)?;
        if self.link.as_ref().is_none_or(|l| {
            l.components.is_empty()
                || l.key != source.root_component_key()
                || l.id != source.root_id()
        }) || self.history().len() != 1
        {
            return Err(DesignError::bad_call("cannot replace component sources"));
        }
        let mut next = source.create_working_model_from_components(keys)?;
        next.design.set_root_id(self.root_id());
        *self = next;
        Ok(())
    }

    /// Add a local instance of an aggregated source under the model root.
    ///
    /// # Errors
    /// Rejects missing sources and invalid placements.
    pub fn add_source_instance(
        &mut self,
        source: ComponentKey,
        transform: crate::types::Transform,
    ) -> DesignResult<crate::OccurrenceKey> {
        let component = self
            .link
            .as_ref()
            .and_then(|l| l.components.iter().find(|(k, _)| *k == source))
            .and_then(|(_, id)| self.component_by_id(id))
            .ok_or_else(|| DesignError::bad_call("missing component source"))?;
        let root = self.root_component_key();
        self.add_existing_component(root, component, transform)
    }

    /// Detach at the current state, retaining all preparation edits.
    pub fn break_link(&mut self) {
        self.link = None;
    }

    /// Copy the base and the committed edits into a distinct design.
    ///
    /// # Errors
    /// Rejects open transactions or a history that fails to replay.
    pub fn duplicate(&self) -> DesignResult<Self> {
        committed(self)?;
        let mut design = Design::from_history(*self.seed(), self.history().to_vec())?;
        design.state.root_name.clone_from(&self.state.root_name);
        Ok(Self {
            design,
            link: self.link.clone(),
        })
    }

    /// Refresh the base and replay preparation edits atomically. Returns false
    /// for unchanged sources. Reacquire design handles after a successful refresh.
    ///
    /// # Errors
    /// Rejects detached, missing or mismatched sources, open transactions,
    /// changes that could retarget selections or local edits, and replay failures.
    pub fn update(&mut self, source: &Design) -> DesignResult<bool> {
        committed(self)?;
        committed(source)?;
        let link = self
            .link
            .as_ref()
            .ok_or_else(|| DesignError::bad_call("detached working model"))?;
        if source.component_id(link.key)? != link.id {
            return Err(DesignError::bad_call("source component changed"));
        }
        if source.state.revision == link.revision {
            return Ok(false);
        }
        let mut fresh = if link.components.is_empty() {
            source.derive_model(link.key, link.selection.clone())?
        } else {
            for (key, id) in &link.components {
                if source.component_id(*key)? != *id {
                    return Err(DesignError::bad_call("component source changed"));
                }
            }
            source.create_working_model_from_components(&self.component_sources())?
        };
        let edits = self
            .history()
            .get(1..)
            .ok_or_else(|| DesignError::bad_call("missing model base"))?;
        if (!edits.is_empty() || link.selection.is_some())
            && fresh.link.as_ref().is_none_or(|f| f.layout != link.layout)
        {
            return Err(DesignError::bad_call("source structure changed"));
        }
        let mut history = fresh.history().to_vec();
        history.extend_from_slice(edits);
        let mut design = Design::from_history(*fresh.seed(), history)?;
        design.set_root_id(self.root_id());
        design.state.root_name.clone_from(&fresh.state.root_name);
        fresh.design = design;
        *self = fresh;
        Ok(true)
    }
}

/// Working models of a local document. Only one model is prepared at a time.
#[derive(Debug, Default)]
pub struct WorkingModels {
    models: std::collections::BTreeMap<String, WorkingModel>,
    active: Option<String>,
}

impl WorkingModels {
    /// Register a model using its persistent root ID and enter preparation.
    ///
    /// # Errors
    /// Rejects duplicate IDs or a switch during an open transaction.
    pub fn insert(&mut self, model: WorkingModel) -> DesignResult<String> {
        committed(&model)?;
        let id = model.root_id();
        if self.models.contains_key(&id) {
            return Err(DesignError::bad_call("duplicate model"));
        }
        self.finish()?;
        self.models.insert(id.clone(), model);
        self.active = Some(id.clone());
        Ok(id)
    }

    /// Read a model by persistent ID.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&WorkingModel> {
        self.models.get(id)
    }

    /// The model currently in preparation.
    #[must_use]
    pub fn active(&self) -> Option<&WorkingModel> {
        self.get(self.active.as_deref()?)
    }

    /// Enter or resume preparation.
    ///
    /// # Errors
    /// Rejects unknown IDs and switching during an open transaction.
    pub fn prepare(&mut self, id: &str) -> DesignResult<&mut WorkingModel> {
        if self.active.as_deref() != Some(id)
            && let Some(active) = self.active()
        {
            committed(active)?;
        }
        let model = self
            .models
            .get_mut(id)
            .ok_or_else(|| DesignError::bad_call("unknown working model"))?;
        self.active = Some(id.to_owned());
        Ok(model)
    }

    /// Leave preparation, retaining the model and its source links.
    ///
    /// # Errors
    /// Rejects open transactions.
    pub fn finish(&mut self) -> DesignResult<()> {
        if let Some(model) = self.active() {
            committed(model)?;
        }
        self.active = None;
        Ok(())
    }

    /// Delete one or several models as a single operation.
    ///
    /// # Errors
    /// Rejects open transactions and unknown, empty or duplicate IDs.
    pub fn delete(&mut self, ids: &[&str]) -> DesignResult<()> {
        if ids.is_empty() {
            return Err(DesignError::bad_call("no models selected"));
        }
        for (i, &id) in ids.iter().enumerate() {
            if ids[..i].contains(&id) {
                return Err(DesignError::bad_call("duplicate model"));
            }
            committed(
                self.get(id)
                    .ok_or_else(|| DesignError::bad_call("unknown working model"))?,
            )?;
        }
        for &id in ids {
            self.models.remove(id);
            if self.active.as_deref() == Some(id) {
                self.active = None;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{PrimitiveShape, SketchPlane};

    fn volume(model: &Design, expected: f64) {
        let solids = model.solid_bodies();
        assert_eq!(solids.len(), 1);
        let actual = solids[0].volume(1e-6).expect("closed solid");
        assert!((actual - expected).abs() < 1e-6, "{actual} vs {expected}");
    }

    #[test]
    fn direct_source_shapes_keep_their_keys_when_a_local_cage_is_added() -> DesignResult<()> {
        use cw_math::{Point3, Vector3};
        let add_box = |d: &mut Design, width: f64| -> DesignResult<()> {
            let owner = d.active_component();
            let mut nets = d.component_forms(owner)?;
            let input = nets
                .create_box_input(
                    Some(Point3::ORIGIN),
                    Some(Vector3::X),
                    Some(Vector3::Y),
                    width,
                    2.,
                    3.,
                )
                .unwrap();
            nets.add_by_shape_input(Some(&cw_tspline::ShapeInput::Box(input)))
                .unwrap();
            let body = nets.bodies_mut().last_mut().unwrap();
            for edge in body.cage().edges().map(|e| e.id()).collect::<Vec<_>>() {
                assert!(body.set_edge_is_creased(edge, true).0);
            }
            d.update_component_forms(owner, &nets)?;
            Ok(())
        };
        let mut source = Design::new_direct();
        add_box(&mut source, 1.)?;
        let mut model = source.create_working_model(source.root_component_key())?;
        let original = model.solid_body_keys()[&0];
        add_box(&mut model, 2.)?;
        assert_eq!(model.solid_body_keys()[&0], original);
        let check = |d: &Design| {
            let solids = d.solid_bodies();
            assert_eq!(solids.len(), 2);
            assert!((solids[0].volume(1e-6).unwrap() - 6.).abs() < 1e-5);
            assert!((solids[1].volume(1e-6).unwrap() - 12.).abs() < 1e-5);
        };
        check(&model);
        model.set_design_type(crate::DesignType::Parametric)?;
        check(&model);
        assert_eq!(model.solid_body_keys().len(), 2);
        assert!(model.undo()?);
        check(&model);

        // Releasing a derived component must release its baked slots too.
        let mut assembly = Design::new_direct();
        let root = assembly.root_component_key();
        let child = assembly.add_new_component(root, IDENTITY)?;
        assembly.activate_occurrence(child)?;
        add_box(&mut assembly, 1.)?;
        assembly.activate_root_component()?;
        for keep_root in [false, true] {
            if keep_root {
                add_box(&mut assembly, 2.)?;
            }
            let mut derived = assembly.create_working_model(root)?;
            let owner = derived.root_component_key();
            let occurrence = derived.component_occurrences(owner)?[0];
            derived.delete_occurrence(occurrence)?;
            derived.set_design_type(crate::DesignType::Parametric)?;
            assert_eq!(
                derived.component_bodies(owner)?.len(),
                usize::from(keep_root)
            );
            assert_eq!(
                derived.component_entries(owner)?.len(),
                usize::from(keep_root)
            );
            assert!(derived.undo()?);
            assert!(derived.undo()?);
            assert_eq!(derived.solid_bodies().len(), 1 + usize::from(keep_root));
        }
        Ok(())
    }

    #[test]
    fn derived_and_local_solids_keep_their_slots_across_history_conversion() -> DesignResult<()> {
        use crate::DesignType;
        let mut source = Design::new_parametric();
        let feature = source.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "2 cm", "3 cm"],
            3,
        )?;
        let length = source.entry_parameters(feature)[0];
        let mut model = source.create_working_model(source.root_component_key())?;
        let base = model.solid_body_keys()[&0];
        let local = model.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "1 cm", "2 cm"],
            3,
        )?;
        let scale = model.add_scale_bodies(&[0], [0.; 3], "2")?;
        let check = |design: &Design, first: f64| {
            let solids = design.solid_bodies();
            assert_eq!(solids.len(), 2);
            assert!((solids[0].volume(1e-6).unwrap() - first).abs() < 1e-6);
            assert!((solids[1].volume(1e-6).unwrap() - 2.).abs() < 1e-6);
        };
        check(&model, 48.);
        model.set_design_type(DesignType::Direct)?;
        check(&model, 48.);
        assert!(model.undo()?);
        check(&model, 48.);
        assert_eq!(model.feature_input_bodies(scale)?, [base]);
        assert_eq!(model.feature_bodies(local)?, [model.solid_body_keys()[&1]]);
        assert!(model.redo()?);
        model.set_design_type(DesignType::Parametric)?;
        check(&model, 48.);
        source.set_parameter_value(length, 2.)?;
        assert!(model.update(&source)?);
        check(&model, 96.);
        let bytes = crate::document::export_f3d_bytes(&model)?;
        let reopened = crate::document::import_f3d_bytes(&bytes)?;
        check(&reopened, 96.);
        model.add_remove_bodies(&[0])?;
        volume(&model, 2.);
        Ok(())
    }

    #[test]
    fn refresh_replays_local_edits_without_changing_the_source() -> DesignResult<()> {
        let mut source = Design::new_parametric();
        let root = source.root_component_key();
        let feature = source.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "2 cm", "3 cm"],
            3,
        )?;
        let length = source.entry_parameters(feature)[0];
        let mut model = source.create_working_model(root)?;
        assert_eq!(model.source_component(), Some(root));
        assert!(!model.undo()?);
        assert!(!model.update(&source)?);
        model.add_scale_bodies(&[0], [0.; 3], "2")?;
        volume(&source, 6.);
        volume(&model, 48.);
        let mut detached = model.duplicate()?;
        detached.break_link();
        assert!(detached.update(&source).is_err());
        source.set_parameter_value(length, 2.)?;
        assert!(model.update(&source)?);
        volume(&model, 96.);
        volume(&detached, 48.);
        assert!(model.undo()?);
        volume(&model, 12.);
        assert!(model.redo()?);
        source.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["1 cm"], 3)?;
        assert!(model.update(&source).is_err());
        volume(&model, 96.);
        Ok(())
    }

    #[test]
    fn selected_component_preserves_profile_geometry_and_omits_siblings() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        d.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["2 cm"], 3)?;
        let occ = d.add_new_component(root, IDENTITY)?;
        let child = d.occurrence_component(occ)?;
        d.activate_occurrence(occ)?;
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_circle(sketch, [0.; 3], 1.)?;
        d.add_extrude_simple(sketch, 0, "2 cm", 3)?;
        d.activate_root_component()?;
        let child_model = d.create_working_model(child)?;
        volume(&child_model, 2. * std::f64::consts::PI);
        assert_eq!(d.create_working_model(root)?.solid_bodies().len(), 2);
        let selected = d.create_working_model_from_bodies(root, &[0])?;
        volume(&selected, 4. * std::f64::consts::PI / 3.);
        assert!(d.create_working_model_from_bodies(root, &[1]).is_err());
        assert!(d.create_working_model_from_bodies(root, &[0, 0]).is_err());
        Ok(())
    }

    #[test]
    fn aggregate_preserves_instances_and_rejects_overlapping_sources() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let mut placement = IDENTITY;
        placement[3] = 7.;
        let first = d.add_new_component(root, placement)?;
        let a = d.occurrence_component(first)?;
        let second = d.add_new_component(root, IDENTITY)?;
        let b = d.occurrence_component(second)?;
        let mut model = d.create_working_model_from_components(&[a])?;
        assert!(model.set_component_sources(&d, &[a, a]).is_err());
        assert_eq!(model.component_sources(), vec![a]);
        model.set_component_sources(&d, &[b, a])?;
        model.set_component_sources(&d, &[a])?;
        model.add_source_instance(a, IDENTITY)?;
        d.set_component_description(a, "revised")?;
        assert!(model.update(&d)?);
        let instances = model.component_occurrences(model.root_component_key())?;
        assert_eq!(instances.len(), 2);
        let local = model.occurrence_component(instances[0])?;
        assert_eq!(model.component_description(local)?, "revised");
        assert_eq!(model.occurrence_transform2(instances[0])?, placement);
        assert_eq!(model.occurrence_component(instances[1])?, local);
        assert_eq!(d.component_occurrences(root)?.len(), 2);
        Ok(())
    }

    #[test]
    fn finish_and_batch_delete_are_atomic() -> DesignResult<()> {
        let d = Design::new_parametric();
        let mut models = WorkingModels::default();
        let a = models.insert(d.create_working_model(d.root_component_key())?)?;
        let copy = models.prepare(&a)?.duplicate()?;
        let b = models.insert(copy)?;
        models.prepare(&b)?.begin_transaction("prepare");
        assert!(models.finish().is_err());
        assert!(models.delete(&[&a, &b]).is_err());
        models.prepare(&b)?.abort_transaction()?;
        models.finish()?;
        assert!(models.active().is_none());
        assert!(models.delete(&[&a, "missing"]).is_err());
        models.prepare(&a)?;
        models.delete(&[&a, &b])?;
        assert!(models.get(&a).is_none() && models.get(&b).is_none() && models.active().is_none());
        Ok(())
    }
}
