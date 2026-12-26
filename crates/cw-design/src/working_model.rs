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
pub struct WorkingModel {
    design: Design,
    link: Option<Link>,
}

#[derive(Clone)]
struct Link {
    key: ComponentKey,
    id: String,
    revision: u64,
    selection: Option<Vec<usize>>,
    layout: Vec<Layout>,
}

#[derive(PartialEq, Clone)]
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
                g.clone()
            } else if let Some(p) = state.sketches.profile_inputs.get(&index) {
                FeatureGeometry::Extrude {
                    sketch: p.sketch,
                    profile: p.profile,
                    operation: BodyOperation::from_api(p.operation),
                }
            } else {
                continue;
            };
            if let FeatureGeometry::Extrude { sketch, .. } | FeatureGeometry::Revolve { sketch, .. } =
                &geometry
                && let Some(g) = state.sketches.sketches.get(sketch)
            {
                layer
                    .sketches
                    .entry(*sketch)
                    .or_insert_with(|| (g.frame.into(), profiles_of(&g.sketch)));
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
        let mut fresh = source.derive_model(link.key, link.selection.clone())?;
        let edits = &self.history()[1..];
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
