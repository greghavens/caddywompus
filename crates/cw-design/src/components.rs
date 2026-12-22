//! The component tree of a design (design-structure.md §7, §8): the components, the
//! occurrences that place them, and the occurrence paths an occurrence is seen through.
//!
//! The root component has the fixed index [`ROOT`]. Every other component exists while
//! at least one of its occurrences exists; an occurrence exists while its creation entry
//! is live (parametric designs) and the component that holds it exists. Occurrence
//! placements are relative to the component that holds the occurrence; the placement of
//! an occurrence seen through a path is the product of the placements along the path.

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use crate::matrix;
use crate::state::State;
use crate::types::{Color, ComponentFolder, Transform};

/// The index of the root component.
pub(crate) const ROOT: u64 = 0;

/// The name of the root component of a new design.
pub(crate) const ROOT_NAME: &str = "(Unsaved)";

/// How a new component is created.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum NewComponentKind {
    /// An ordinary local component.
    #[default]
    Local,
    /// A local sheet-metal component (the design's active sheet-metal rule applies).
    SheetMetal,
    /// A new external component, written to its own file in `folder` when the parent
    /// design is saved.
    External {
        /// The folder the component's design is saved into.
        folder: String,
        /// Whether it is a sheet-metal component.
        sheet_metal: bool,
    },
}

/// One component.
#[derive(Clone, Debug)]
pub(crate) struct ComponentData {
    /// The name.
    pub name: String,
    /// The persistent id, created with the component.
    pub id: String,
    /// The creation index (0 for the root component).
    pub creation_index: u64,
    /// The part number; `None` follows the name.
    pub part_number: Option<String>,
    /// The description.
    pub description: String,
    /// The override opacity, stored in single precision without a range check.
    pub opacity: f32,
    /// The component colour.
    pub color: Option<Color>,
    /// The folder light bulbs, by [`ComponentFolder::index`].
    pub folder_bulbs: [bool; 8],
    /// The instance number the next occurrence of this component takes.
    pub next_instance: u64,
    /// How the component was created.
    pub kind: NewComponentKind,
}

impl ComponentData {
    /// A new component.
    pub fn new(name: String, id: String, creation_index: u64, kind: NewComponentKind) -> Self {
        Self {
            name,
            id,
            creation_index,
            part_number: None,
            description: String::new(),
            opacity: 1.0,
            color: None,
            folder_bulbs: [true; 8],
            next_instance: 1,
            kind,
        }
    }

    /// The part number: the stored one, or the name.
    pub fn part_number(&self) -> &str {
        self.part_number.as_deref().unwrap_or(&self.name)
    }

    /// A folder's light bulb.
    pub fn folder_bulb(&self, folder: ComponentFolder) -> bool {
        self.folder_bulbs[folder.index()]
    }
}

/// The persistent id a component created by a history that recorded none takes: a
/// stable function of the design-local index.
pub(crate) fn fallback_component_id(index: u64) -> String {
    format!("00000000-0000-4000-8000-{index:012x}")
}

impl State {
    /// Whether a component exists at the current marker.
    pub fn component_live(&self, component: u64) -> bool {
        component == ROOT
            || self
                .occurrences
                .iter()
                .any(|(i, o)| o.component == component && self.occurrence_live(*i))
    }

    /// The components that exist at the current marker, root first, then in creation
    /// order.
    pub fn live_components(&self) -> Vec<u64> {
        let mut list: Vec<(u64, u64)> = self
            .components
            .iter()
            .filter(|(i, _)| self.component_live(**i))
            .map(|(i, c)| (c.creation_index, *i))
            .collect();
        list.sort_unstable();
        list.into_iter().map(|(_, i)| i).collect()
    }

    /// The occurrences a component holds directly that exist at the current marker, in
    /// creation order.
    pub fn child_occurrences(&self, component: u64) -> Vec<u64> {
        self.occurrences
            .iter()
            .filter(|(i, o)| o.parent == component && self.occurrence_live(**i))
            .map(|(i, _)| *i)
            .collect()
    }

    /// Every occurrence path in a component's context, depth first: each occurrence the
    /// component holds, followed by the paths through it.
    pub fn all_paths(&self, component: u64) -> Vec<Vec<u64>> {
        let mut out = Vec::new();
        let mut seen = BTreeSet::new();
        self.collect_paths(component, &mut Vec::new(), &mut out, &mut seen);
        out
    }

    fn collect_paths(
        &self,
        component: u64,
        prefix: &mut Vec<u64>,
        out: &mut Vec<Vec<u64>>,
        seen: &mut BTreeSet<u64>,
    ) {
        // A component never contains itself, so the walk cannot revisit a component on
        // the current branch; the guard keeps a malformed state from looping.
        if !seen.insert(component) {
            return;
        }
        for child in self.child_occurrences(component) {
            prefix.push(child);
            out.push(prefix.clone());
            let target = self.occurrences[&child].component;
            self.collect_paths(target, prefix, out, seen);
            prefix.pop();
        }
        seen.remove(&component);
    }

    /// Whether a path is valid: every occurrence exists, and each one after the first is
    /// held by the component the one before it references. Returns the context
    /// component (the holder of the first occurrence).
    pub fn path_context(&self, path: &[u64]) -> Option<u64> {
        let first = self.occurrences.get(path.first()?)?;
        let mut holder = first.component;
        for (k, i) in path.iter().enumerate() {
            let o = self.occurrences.get(i)?;
            if !self.occurrence_live(*i) || (k > 0 && o.parent != holder) {
                return None;
            }
            holder = o.component;
        }
        Some(first.parent)
    }

    /// The placement of an occurrence relative to the component that holds it: a
    /// pending move, otherwise the placement the live snapshots give.
    pub fn local_transform(&self, occurrence: u64) -> Option<Transform> {
        let o = self.occurrences.get(&occurrence)?;
        Some(
            o.pending
                .or_else(|| self.computed_transform(occurrence))
                .unwrap_or(o.base),
        )
    }

    /// The placement of a path in its context: the product of the local placements.
    pub fn path_transform(&self, path: &[u64]) -> Option<Transform> {
        let locals: Option<Vec<Transform>> =
            path.iter().map(|i| self.local_transform(*i)).collect();
        locals.map(|l| matrix::compose(l.iter()))
    }

    /// Whether `inner` is `outer` or is placed, at any depth, inside `outer`.
    pub fn contains(&self, outer: u64, inner: u64) -> bool {
        if outer == inner {
            return true;
        }
        self.child_occurrences(outer)
            .into_iter()
            .any(|o| self.contains(self.occurrences[&o].component, inner))
    }

    /// The number of live occurrences of a component anywhere in the design.
    pub fn instance_count(&self, component: u64) -> usize {
        self.occurrences
            .iter()
            .filter(|(i, o)| o.component == component && self.occurrence_live(**i))
            .count()
    }
}
