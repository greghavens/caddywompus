//! The component tree of a design (design-structure.md §7, §8): the components, the
//! occurrences that place them, and the operations that build and edit the tree.
//!
//! The root component has the fixed index [`ROOT`]. Every other component exists while
//! at least one of its occurrences exists; an occurrence exists while its creation entry
//! is live (parametric designs), no live move has replaced it, and the component that
//! holds it exists. Occurrence placements are relative to the component that holds the
//! occurrence.
//!
//! Naming. A new component without an explicit name reads as `Component<n>`, where `n`
//! is its creation number from one design-wide counter that only goes up (undo rolls it
//! back with the creation). A name another component already uses gets ` (N)` appended,
//! with the first free `N` from 1. An occurrence is named after its component, a colon
//! and its instance number, from a per-component counter that only goes up.

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering};

use serde::{Deserialize, Serialize};

use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::journal::{ComponentTree, CopiedChild, CopiedEntry, Op, PasteMode};
use crate::matrix;
use crate::params::ParamOwner;
use crate::recompute::BodyExtent;
use crate::state::{DirectBody, EntryData, Occurrence, State, internal_literal};
use crate::types::{
    Color, ComponentFolder, ComponentKey, IDENTITY, SketchDimensionKind, Transform,
    feature_class_from_index,
};

/// The index of the root component.
pub(crate) const ROOT: u64 = 0;

/// The name the root component of a design that was never saved reads as.
pub const UNSAVED_ROOT_NAME: &str = "Unsaved design";

/// How a new component is created.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum NewComponentKind {
    /// An ordinary local component.
    #[default]
    Local,
    /// A local sheet-metal component (the design's active sheet-metal rule applies).
    SheetMetal,
    /// A new external component, written to its own design file in `folder` when the
    /// parent design is saved.
    External {
        /// The folder the component's design file is written into.
        folder: String,
        /// Whether it is a sheet-metal component.
        sheet_metal: bool,
    },
    /// The top component of a referenced design file (read-only).
    Reference {
        /// The referenced file.
        path: String,
    },
    /// A component inside a referenced design (read-only).
    ReferencedChild,
}

impl NewComponentKind {
    /// Whether the component belongs to a referenced design and cannot be edited.
    #[must_use]
    pub const fn is_read_only(&self) -> bool {
        matches!(self, Self::Reference { .. } | Self::ReferencedChild)
    }
}

/// One component.
#[derive(Clone, Debug)]
pub(crate) struct ComponentData {
    /// The stored name; `None` reads as the default name.
    pub name: Option<String>,
    /// The persistent id, created with the component.
    pub id: String,
    /// The creation number (0 for the root component).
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
    /// The last instance number taken by an occurrence of this component.
    pub instances: u64,
    /// How the component was created.
    pub kind: NewComponentKind,
    /// The number of committed changes to the component's content.
    pub revision: u64,
}

impl ComponentData {
    /// A new component.
    pub fn new(
        name: Option<String>,
        id: String,
        creation_index: u64,
        kind: NewComponentKind,
    ) -> Self {
        Self {
            name,
            id,
            creation_index,
            part_number: None,
            description: String::new(),
            opacity: 1.0,
            color: None,
            folder_bulbs: [true; 8],
            instances: 0,
            kind,
            revision: 0,
        }
    }

    /// The name (the default name when none is stored).
    pub fn display_name(&self) -> String {
        self.name
            .clone()
            .unwrap_or_else(|| format!("Component{}", self.creation_index))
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

/// The revision id of a component: a UUID-shaped text that changes with every committed
/// change to the component and returns with undo.
pub(crate) fn revision_id(id: &str, revision: u64) -> String {
    // Two 64-bit FNV-1a hashes over the id and the revision give the 128 bits.
    let hash = |seed: u64| {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ seed;
        for b in id.bytes().chain(revision.to_le_bytes()) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
        h
    };
    let mut bytes = [0u8; 16];
    bytes[..8].copy_from_slice(&hash(1).to_le_bytes());
    bytes[8..].copy_from_slice(&hash(2).to_le_bytes());
    bytes[6] = (bytes[6] & 0x0f) | 0x40;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    format!(
        "{}-{}-{}-{}-{}",
        &hex[0..8],
        &hex[8..12],
        &hex[12..16],
        &hex[16..20],
        &hex[20..32]
    )
}

/// The colour cycle new components take their colours from, in order. The index into
/// it is shared by every design in the process, starts at 0 when the process starts
/// and wraps at the end.
pub const COLOR_CYCLE: [Color; 12] = [
    Color::rgb(70, 130, 180),
    Color::rgb(205, 92, 92),
    Color::rgb(60, 179, 113),
    Color::rgb(218, 165, 32),
    Color::rgb(147, 112, 219),
    Color::rgb(72, 209, 204),
    Color::rgb(244, 164, 96),
    Color::rgb(176, 196, 222),
    Color::rgb(199, 21, 133),
    Color::rgb(107, 142, 35),
    Color::rgb(100, 149, 237),
    Color::rgb(188, 143, 143),
];

static COLOR_CYCLE_INDEX: AtomicUsize = AtomicUsize::new(0);

/// Takes the next colour of the cycle and moves the process-wide index on.
pub(crate) fn next_cycle_color() -> Color {
    let i = COLOR_CYCLE_INDEX.fetch_add(1, Ordering::Relaxed);
    COLOR_CYCLE[i % COLOR_CYCLE.len()]
}

/// Whether a placement is rigid: an orthonormal, right-handed rotation with a
/// translation and the last row `0 0 0 1`, every element finite.
#[must_use]
pub fn is_rigid(t: &Transform) -> bool {
    const TOL: f64 = 1e-9;
    if !matrix::is_finite(t) {
        return false;
    }
    if t[12].abs() > TOL || t[13].abs() > TOL || t[14].abs() > TOL || (t[15] - 1.0).abs() > TOL {
        return false;
    }
    for a in 0..3 {
        for b in 0..3 {
            let dot: f64 = (0..3).map(|r| t[r * 4 + a] * t[r * 4 + b]).sum();
            let want = if a == b { 1.0 } else { 0.0 };
            if (dot - want).abs() > TOL {
                return false;
            }
        }
    }
    matrix::determinant(t) > 0.0
}

/// Strips a trailing version suffix (a space, `v` and digits) from a design name.
#[must_use]
pub fn strip_version_suffix(name: &str) -> &str {
    if let Some((head, tail)) = name.rsplit_once(" v")
        && !tail.is_empty()
        && tail.bytes().all(|b| b.is_ascii_digit())
    {
        return head;
    }
    name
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
        // A component never contains itself; the guard keeps a malformed state from
        // looping.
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

    /// The context component of a valid path (the holder of its first occurrence):
    /// every occurrence exists, and each one after the first is held by the component
    /// the one before it places.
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

    /// The placement of a path in its context: the parent path's placement times the
    /// last occurrence's placement relative to it.
    ///
    /// A position override is held for an occurrence path `q` and moves the last occurrence of `q` in the context of `q`: it multiplies
    /// `q`'s placement from the left. It applies to every path that ends with `q`, so
    /// an override held for a path in a sub-component's context moves the occurrence in
    /// every instance of that sub-component, and one held for a path in the root's
    /// context moves that one path only. Shorter suffixes apply first.
    pub fn path_transform(&self, path: &[u64]) -> Option<Transform> {
        let (leaf, parent) = path.split_last()?;
        let mut relative = self.local_transform(*leaf)?;
        for start in (0..path.len()).rev() {
            let suffix = &path[start..];
            if let Some(o) = self.path_override(suffix) {
                let head = &suffix[..suffix.len() - 1];
                let frame = if head.is_empty() {
                    IDENTITY
                } else {
                    self.path_transform(head)?
                };
                let inverse = matrix::inverse(&frame)?;
                relative = matrix::compose([&inverse, &o, &frame, &relative]);
            }
        }
        if parent.is_empty() {
            return Some(relative);
        }
        Some(matrix::multiply(&self.path_transform(parent)?, &relative))
    }

    /// The override that makes a path's placement `wanted`: the delta between the
    /// wanted and the current placement, combined with the override already held.
    pub fn override_for(&self, path: &[u64], wanted: &Transform) -> Option<Transform> {
        let current = self.path_transform(path)?;
        let held = self.path_override(path).unwrap_or(IDENTITY);
        let inverse = matrix::inverse(&current)?;
        Some(matrix::compose([wanted, &inverse, &held]))
    }

    /// Whether an occurrence is grounded: in a parametric design the latest live
    /// grounding entry decides; otherwise the stored flag.
    pub fn is_grounded(&self, occurrence: u64) -> bool {
        let Some(o) = self.occurrences.get(&occurrence) else {
            return false;
        };
        let mut grounded = o.grounded;
        for (pos, e) in self.entries.iter().enumerate() {
            if pos >= self.marker {
                break;
            }
            if let EntryData::Ground {
                occurrence: g,
                grounded: on,
                ..
            } = &e.data
                && *g == occurrence
                && !e.suppressed
            {
                grounded = *on;
            }
        }
        grounded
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

    /// The light bulb of the last occurrence of a path: the bulb records are searched
    /// from the outermost context inward (the longest suffix of the path first), the
    /// first record held for a suffix of the path wins, and without one the native
    /// occurrence's own bulb applies.
    pub fn path_bulb(&self, path: &[u64]) -> bool {
        for start in 0..path.len().saturating_sub(1) {
            if let Some(on) = self.path_bulbs.get(&path[start..]) {
                return *on;
            }
        }
        path.last()
            .and_then(|o| self.occurrences.get(o))
            .is_some_and(|o| o.light_bulb)
    }

    /// Sets the light bulb of a path: a native occurrence's own bulb, or the record of a
    /// longer path.
    pub fn set_path_bulb(&mut self, path: &[u64], on: bool) {
        if path.len() == 1 {
            if let Some(o) = self.occurrences.get_mut(&path[0]) {
                o.light_bulb = on;
            }
        } else {
            self.path_bulbs.insert(path.to_vec(), on);
        }
    }

    /// Whether a path is visible: every light bulb along it is on.
    pub fn path_visible(&self, path: &[u64]) -> bool {
        (1..=path.len()).all(|k| self.path_bulb(&path[..k]))
    }

    /// The first occurrence path from the root, depth first, that places a component
    /// (empty for the root component itself).
    pub fn first_path_to(&self, component: u64) -> Option<Vec<u64>> {
        if component == ROOT {
            return Some(Vec::new());
        }
        self.all_paths(ROOT).into_iter().find(|p| {
            p.last()
                .is_some_and(|o| self.occurrences[o].component == component)
        })
    }

    /// Isolates a path, or clears the isolation. Isolating first clears any earlier
    /// isolation, then switches off the bulb of every other occurrence seen from the
    /// root that is not on the way to the path or inside it (each one recorded), and
    /// switches on the bulbs on the way to it. Clearing switches back on the recorded
    /// occurrences that still exist and are still off.
    pub fn isolate(&mut self, path: Option<&[u64]>) {
        if self.isolated.take().is_some() {
            for p in std::mem::take(&mut self.isolation_hidden) {
                if self.path_context(&p) == Some(ROOT) && !self.path_bulb(&p) {
                    self.set_path_bulb(&p, true);
                }
            }
        }
        let Some(path) = path else {
            return;
        };
        for k in 1..=path.len() {
            if !self.path_bulb(&path[..k]) {
                self.set_path_bulb(&path[..k], true);
            }
        }
        for p in self.all_paths(ROOT) {
            if path.starts_with(&p) || p.starts_with(path) {
                continue;
            }
            if self.path_bulb(&p) {
                self.set_path_bulb(&p, false);
                self.isolation_hidden.push(p);
            }
        }
        self.isolated = Some(path.to_vec());
    }

    /// The display name of a component (the root's is decided by the design).
    pub fn component_name(&self, component: u64) -> String {
        if component == ROOT {
            return self.root_name.clone();
        }
        self.components
            .get(&component)
            .map(ComponentData::display_name)
            .unwrap_or_default()
    }

    /// The part number of a component: the stored one, or the component name.
    pub fn part_number(&self, component: u64) -> String {
        match self
            .components
            .get(&component)
            .and_then(|c| c.part_number.clone())
        {
            Some(p) => p,
            None => self.component_name(component),
        }
    }

    /// `wanted`, or `wanted (N)` with the first free `N` from 1 when another component
    /// already uses it.
    pub fn unique_component_name(&self, wanted: &str, except: Option<u64>) -> String {
        let used: BTreeSet<String> = self
            .components
            .keys()
            .filter(|i| Some(**i) != except && self.component_live(**i))
            .map(|i| self.component_name(*i))
            .collect();
        if !used.contains(wanted) {
            return wanted.to_owned();
        }
        (1..)
            .map(|n| format!("{wanted} ({n})"))
            .find(|n| !used.contains(n))
            .unwrap_or_else(|| wanted.to_owned())
    }

    /// Notes a committed change to a component's content: its revision moves to a value
    /// mixed from the operation being applied, so a different change never returns an
    /// earlier revision and undo, which replays the history, restores it.
    pub fn touch(&mut self, component: u64) {
        let digest = self.op_digest;
        if let Some(c) = self.components.get_mut(&component) {
            let mut h = c.revision ^ 0x9e37_79b9_7f4a_7c15;
            for b in digest.to_le_bytes() {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0000_0100_0000_01b3);
            }
            c.revision = h;
        }
    }

    /// Creates a component: an explicit name made unique, or the default name of its
    /// creation number (stored only when another component already uses it).
    pub fn new_component(
        &mut self,
        index: u64,
        name: Option<String>,
        id: String,
        color: Option<Color>,
        kind: NewComponentKind,
    ) {
        self.names.component += 1;
        let number = self.names.component;
        let wanted = name.unwrap_or_else(|| format!("Component{number}"));
        let unique = self.unique_component_name(&wanted, None);
        let stored = (unique != format!("Component{number}")).then_some(unique);
        let mut data = ComponentData::new(stored, id, number, kind);
        data.color = color;
        self.components.insert(index, data);
    }

    /// Takes the instance number of a new occurrence of a component: the next number of
    /// the component's counter, which only goes up; an occurrence of a component of a
    /// referenced design takes the lowest number no live occurrence uses.
    pub fn take_instance(&mut self, component: u64) -> u64 {
        let read_only = self
            .components
            .get(&component)
            .is_some_and(|c| c.kind.is_read_only());
        if read_only {
            let used: BTreeSet<u64> = self
                .occurrences
                .iter()
                .filter(|(i, o)| o.component == component && self.occurrence_live(**i))
                .map(|(_, o)| o.instance)
                .collect();
            return (1..).find(|n| !used.contains(n)).unwrap_or(1);
        }
        self.components.get_mut(&component).map_or(1, |c| {
            c.instances += 1;
            c.instances
        })
    }

    /// Places a new occurrence of `component` inside `parent`, with a creation entry in
    /// a parametric design (unless the component belongs to a referenced design).
    pub fn place_instance(
        &mut self,
        occurrence: u64,
        parent: u64,
        component: u64,
        transform: Transform,
    ) {
        let instance = self.take_instance(component);
        self.occurrences.insert(
            occurrence,
            Occurrence {
                parent,
                component,
                instance,
                base: transform,
                pending: None,
                light_bulb: true,
                entry: None,
                moved_by: None,
                grounded: false,
                ground_to_parent: false,
            },
        );
        self.touch(parent);
    }

    /// Records the creation entry of an occurrence (parametric designs).
    pub fn add_occurrence_entry(
        &mut self,
        occurrence: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if !self.parametric() {
            return Ok(());
        }
        let parent = self.occurrences[&occurrence].parent;
        let previous = self.owner_override.replace(parent);
        let entry = self.insert_at_marker(EntryData::Occurrence { occurrence }, events);
        self.owner_override = previous;
        let entry = entry?;
        if let Some(o) = self.occurrences.get_mut(&occurrence) {
            o.entry = Some(entry);
        }
        Ok(())
    }

    /// Renames a component (made unique among the other components).
    pub fn rename_component(&mut self, component: u64, name: &str) {
        if self.component_name(component) == name {
            return;
        }
        let unique = self.unique_component_name(name, Some(component));
        if let Some(c) = self.components.get_mut(&component) {
            c.name = Some(unique);
        }
        self.touch(component);
    }

    /// Removes a native occurrence. When it was the component's last occurrence the
    /// component goes too, with its own entries, its child occurrences and its bodies.
    pub fn remove_occurrence(
        &mut self,
        occurrence: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let Some(o) = self.occurrences.remove(&occurrence) else {
            return Ok(());
        };
        let contains = |p: &Vec<u64>| p.contains(&occurrence);
        self.path_overrides.retain(|p, _| !contains(p));
        self.path_bulbs.retain(|p, _| !contains(p));
        self.unselectable.retain(|p| !contains(p));
        if contains(&self.active) {
            self.active.clear();
        }
        self.touch(o.parent);
        events.push(DesignEvent::OccurrenceDeleted {
            occurrence: self.occurrence_key(occurrence),
        });
        let others = self
            .occurrences
            .values()
            .any(|x| x.component == o.component);
        if others || o.component == ROOT {
            return Ok(());
        }
        self.release_component(o.component, events)
    }

    /// Removes a component that no occurrence places any more: first its own entries
    /// (their deletion removes the occurrences they created), then the occurrences it
    /// holds without an entry, then its bodies.
    pub(crate) fn release_component(
        &mut self,
        component: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let owned: Vec<u64> = self
            .entries
            .iter()
            .filter(|e| e.component == component)
            .map(|e| e.index)
            .collect();
        for e in owned {
            if self.entry(e).is_some() {
                self.delete_entry(e, events)?;
            }
        }
        let held: Vec<u64> = self
            .occurrences
            .iter()
            .filter(|(_, x)| x.parent == component)
            .map(|(i, _)| *i)
            .collect();
        for h in held {
            self.remove_occurrence(h, events)?;
        }
        self.direct_bodies.retain(|b| {
            if b.component != component {
                return true;
            }
            let key = (b.source, b.ordinal);
            if self.frozen.remove(&key).is_some() {
                self.baked_bodies = self.baked_bodies.saturating_sub(1);
            }
            self.frozen_forms.remove(&key);
            self.body_bulbs.remove(&key);
            false
        });
        self.fixed_bodies.retain(|b| b.component != component);
        self.derived_bodies.retain(|b| b.component != component);
        self.derived_solids.remove(&component);
        self.components.remove(&component);
        events.push(DesignEvent::ComponentDeleted {
            component: ComponentKey {
                design: self.uid,
                index: component,
            },
        });
        Ok(())
    }

    /// The content of a component as a paste writes it. `deep` copies the child
    /// components as well (otherwise children are new instances of the same
    /// components); `as_bodies` writes bodies instead of features (a referenced design
    /// or a design without history); `literal` writes parameter values instead of
    /// expressions (a copy into another design).
    pub fn component_tree(
        &self,
        component: u64,
        deep: bool,
        as_bodies: bool,
        literal: bool,
        fresh: &mut dyn FnMut(&ComponentData) -> (String, Option<Color>),
    ) -> ComponentTree {
        let c = &self.components[&component];
        let (id, color) = fresh(c);
        let mut entries = Vec::new();
        if as_bodies || !self.parametric() {
            for b in self.bodies().iter().filter(|b| b.component == component) {
                entries.push(CopiedEntry::Body(b.extent.map(|e| {
                    [e.min[0], e.min[1], e.min[2], e.max[0], e.max[1], e.max[2]]
                })));
            }
        } else {
            for e in self.entries.iter().filter(|e| e.component == component) {
                let params: Vec<(String, String)> = self
                    .params
                    .owned_by(e.index)
                    .into_iter()
                    .filter_map(|i| {
                        let role = match &self.params.record(i)?.owner {
                            ParamOwner::Model { role, .. } => role.clone(),
                            ParamOwner::User => return None,
                        };
                        let expr = if literal {
                            internal_literal(self.params.value(i).unwrap_or(0.0), &role)
                        } else {
                            self.params.param(i)?.expression().to_owned()
                        };
                        Some((role, expr))
                    })
                    .collect();
                match &e.data {
                    EntryData::Feature { class, .. } => entries.push(CopiedEntry::Feature {
                        class: class.index(),
                        roles: params.iter().map(|(r, _)| r.clone()).collect(),
                        expressions: params.into_iter().map(|(_, x)| x).collect(),
                    }),
                    EntryData::Sketch { name, .. } => {
                        entries.push(CopiedEntry::Sketch(name.clone(), params));
                    }
                    _ => {}
                }
            }
        }
        let children = self
            .child_occurrences(component)
            .into_iter()
            .map(|o| {
                let x = &self.occurrences[&o];
                let transform = self.local_transform(o).unwrap_or(x.base);
                if deep {
                    CopiedChild::Tree {
                        transform,
                        tree: self.component_tree(x.component, true, as_bodies, literal, fresh),
                    }
                } else {
                    CopiedChild::Existing {
                        component: x.component,
                        transform,
                    }
                }
            })
            .collect();
        ComponentTree {
            name: c.name.clone(),
            id,
            color,
            part_number: c.part_number.clone(),
            description: c.description.clone(),
            opacity: c.opacity,
            entries,
            children,
        }
    }

    /// Writes a pasted tree: a new component with one occurrence in `parent`, or the
    /// tree's contents into `parent` itself. Returns the new occurrence.
    pub fn apply_paste(
        &mut self,
        parent: u64,
        transform: Transform,
        tree: &ComponentTree,
        mode: &PasteMode,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<Option<u64>> {
        if !self.component_live(parent) {
            return Err(DesignError::internal("paste into a missing component"));
        }
        if *mode == PasteMode::IntoParent {
            self.write_contents(parent, tree, mode, events)?;
            return Ok(None);
        }
        let kind = match mode {
            PasteMode::Reference { path } => NewComponentKind::Reference { path: path.clone() },
            _ if self
                .components
                .get(&parent)
                .is_some_and(|c| c.kind.is_read_only()) =>
            {
                NewComponentKind::ReferencedChild
            }
            _ => NewComponentKind::Local,
        };
        let component = self.alloc();
        self.new_component(
            component,
            tree.name.clone(),
            tree.id.clone(),
            tree.color,
            kind,
        );
        if let Some(c) = self.components.get_mut(&component) {
            c.part_number.clone_from(&tree.part_number);
            c.description.clone_from(&tree.description);
            c.opacity = tree.opacity;
        }
        events.push(DesignEvent::ComponentAdded {
            component: ComponentKey {
                design: self.uid,
                index: component,
            },
        });
        let occurrence = self.alloc();
        self.place_instance(occurrence, parent, component, transform);
        let read_only_parent = self
            .components
            .get(&parent)
            .is_some_and(|c| c.kind.is_read_only());
        if !read_only_parent {
            self.add_occurrence_entry(occurrence, events)?;
        }
        events.push(DesignEvent::OccurrenceAdded {
            occurrence: self.occurrence_key(occurrence),
        });
        self.write_contents(component, tree, mode, events)?;
        Ok(Some(occurrence))
    }

    pub(crate) fn write_contents(
        &mut self,
        component: u64,
        tree: &ComponentTree,
        mode: &PasteMode,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let previous = self.owner_override.replace(component);
        let result = self.write_contents_inner(component, tree, mode, events);
        self.owner_override = previous;
        result
    }

    fn write_contents_inner(
        &mut self,
        component: u64,
        tree: &ComponentTree,
        mode: &PasteMode,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let read_only = self
            .components
            .get(&component)
            .is_some_and(|c| c.kind.is_read_only());
        let mut copied_bodies = Vec::new();
        let mut derived = None;
        for e in &tree.entries {
            match e {
                CopiedEntry::Feature {
                    class,
                    roles,
                    expressions,
                } if !read_only => {
                    feature_class_from_index(*class)
                        .ok_or_else(|| DesignError::internal("unknown feature class"))?;
                    self.apply_add_feature(*class, roles, expressions, events)?;
                }
                CopiedEntry::Sketch(name, dims) if !read_only && self.parametric() => {
                    let sketch = self.insert_at_marker(
                        EntryData::Sketch {
                            name: name.clone(),
                            light_bulb: true,
                        },
                        events,
                    )?;
                    for (role, expr) in dims {
                        let kind = SketchDimensionKind::of_role(role)
                            .unwrap_or(SketchDimensionKind::Linear);
                        self.apply_sketch_dimension(sketch, kind, expr, events)?;
                    }
                }
                CopiedEntry::Solids(solids) => derived = Some(solids),
                CopiedEntry::Body(extent) => {
                    let source = self.alloc();
                    let body = DirectBody {
                        source,
                        ordinal: 0,
                        component,
                        extent: extent.map(|e| BodyExtent {
                            min: [e[0], e[1], e[2]],
                            max: [e[3], e[4], e[5]],
                        }),
                    };
                    copied_bodies.push(body);
                }
                _ => {}
            }
        }
        if let Some(solids) = derived {
            if self.parametric() {
                self.derived_solids.insert(component, solids.clone());
                self.derived_bodies.extend(copied_bodies);
            } else {
                // Direct designs have no timeline for replaying a derived
                // layer. Keep each shape with its key from the outset.
                let shapes = solids.build();
                if shapes.len() != copied_bodies.len() {
                    return Err(DesignError::internal("derived body count changed"));
                }
                for (record, shape) in copied_bodies.into_iter().zip(shapes) {
                    self.frozen.insert((record.source, record.ordinal), shape);
                    self.direct_bodies.push(record);
                    self.baked_bodies += 1;
                }
            }
        } else if read_only || self.parametric() {
            self.fixed_bodies.extend(copied_bodies);
        } else {
            self.direct_bodies.extend(copied_bodies);
        }
        for child in &tree.children {
            match child {
                CopiedChild::Existing {
                    component: c,
                    transform,
                } => {
                    if !self.component_live(*c) || self.contains(*c, component) {
                        return Err(DesignError::internal("paste of a missing component"));
                    }
                    let occurrence = self.alloc();
                    self.place_instance(occurrence, component, *c, *transform);
                    if !read_only {
                        self.add_occurrence_entry(occurrence, events)?;
                    }
                }
                CopiedChild::Tree { transform, tree } => {
                    let child_mode = match mode {
                        PasteMode::Reference { .. } => PasteMode::Embed,
                        m => m.clone(),
                    };
                    let child_mode = if child_mode == PasteMode::IntoParent {
                        PasteMode::Embed
                    } else {
                        child_mode
                    };
                    self.apply_paste(component, *transform, tree, &child_mode, events)?;
                }
            }
        }
        self.touch(component);
        Ok(())
    }
}

impl State {
    fn component_event(&self, component: u64) -> DesignEvent {
        DesignEvent::ComponentChanged {
            component: ComponentKey {
                design: self.uid,
                index: component,
            },
        }
    }

    fn component_mut(&mut self, component: u64) -> DesignResult<&mut ComponentData> {
        self.components
            .get_mut(&component)
            .ok_or_else(|| DesignError::internal("change of an unknown component"))
    }

    fn known_occurrence(&self, occurrence: u64) -> DesignResult<()> {
        if self.occurrences.contains_key(&occurrence) {
            Ok(())
        } else {
            Err(DesignError::internal("change of an unknown occurrence"))
        }
    }

    /// Applies a component or occurrence operation.
    pub(crate) fn apply_assembly(
        &mut self,
        op: &Op,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        match op {
            Op::SetComponentName(c, name) => {
                self.component_mut(*c)?;
                self.rename_component(*c, name);
                events.push(self.component_event(*c));
            }
            Op::SetPartNumber(c, text) => {
                self.component_mut(*c)?.part_number = Some(text.clone());
                self.touch(*c);
                events.push(self.component_event(*c));
            }
            Op::SetDescription(c, text) => {
                self.component_mut(*c)?.description.clone_from(text);
                self.touch(*c);
                events.push(self.component_event(*c));
            }
            Op::SetOpacity(c, value) => {
                self.component_mut(*c)?.opacity = *value;
                self.touch(*c);
                events.push(self.component_event(*c));
            }
            Op::SetComponentColor(c, color) => {
                self.component_mut(*c)?.color = Some(*color);
                self.touch(*c);
                events.push(self.component_event(*c));
            }
            Op::SetFolderBulb(c, folder, on) => {
                self.component_mut(*c)?.folder_bulbs[folder.index()] = *on;
                self.touch(*c);
                events.push(self.component_event(*c));
                events.push(DesignEvent::DisplayChanged);
            }
            Op::PasteTree {
                parent,
                transform,
                tree,
                mode,
            } => {
                self.apply_paste(*parent, *transform, tree, mode, events)?;
            }
            Op::AddInstance {
                parent,
                component,
                transform,
            } => {
                if !self.component_live(*parent)
                    || !self.component_live(*component)
                    || self.contains(*component, *parent)
                {
                    return Err(DesignError::internal("instance that cannot be placed"));
                }
                let occurrence = self.alloc();
                self.place_instance(occurrence, *parent, *component, *transform);
                let read_only = self
                    .components
                    .get(parent)
                    .is_some_and(|c| c.kind.is_read_only());
                if !read_only {
                    self.add_occurrence_entry(occurrence, events)?;
                }
                events.push(DesignEvent::OccurrenceAdded {
                    occurrence: self.occurrence_key(occurrence),
                });
            }
            Op::SetOccurrenceBase(o, t) => {
                self.known_occurrence(*o)?;
                if let Some(o) = self.occurrences.get_mut(o) {
                    o.base = *t;
                }
                events.push(DesignEvent::PositionsChanged);
            }
            Op::DeleteOccurrence(o) => {
                self.known_occurrence(*o)?;
                let entry = self.occurrences[o]
                    .entry
                    .filter(|e| self.entry(*e).is_some());
                match entry {
                    Some(e) => {
                        let replaced = match self.entry(e).map(|x| &x.data) {
                            Some(EntryData::MovedOccurrence { replaces, .. }) => Some(*replaces),
                            _ => None,
                        };
                        self.delete_entry(e, events)?;
                        // Deleting a moved occurrence deletes it; the occurrence the
                        // move replaced does not come back.
                        if let Some(r) = replaced {
                            self.remove_occurrence(r, events)?;
                        }
                    }
                    None => self.remove_occurrence(*o, events)?,
                }
                self.sync_component_marker();
            }
            Op::SetPathOverride(path, t) => {
                if self.path_context(path).is_none() {
                    return Err(DesignError::internal("override of an invalid path"));
                }
                if self.parametric() {
                    self.pending_paths.insert(path.clone(), *t);
                } else {
                    self.path_overrides.insert(path.clone(), *t);
                }
                events.push(DesignEvent::PositionsChanged);
            }
            Op::PlacePath(path, wanted) => {
                let o = self
                    .override_for(path, wanted)
                    .ok_or_else(|| DesignError::internal("placement of an invalid path"))?;
                if self.parametric() {
                    self.pending_paths.insert(path.clone(), o);
                } else {
                    self.path_overrides.insert(path.clone(), o);
                }
                events.push(DesignEvent::PositionsChanged);
            }
            Op::SetPathBulb(path, on) => {
                if self.path_context(path).is_none() {
                    return Err(DesignError::internal("light bulb of an invalid path"));
                }
                self.set_path_bulb(path, *on);
                events.push(DesignEvent::DisplayChanged);
            }
            Op::SetGrounded(o, on) => {
                self.known_occurrence(*o)?;
                if self.parametric() {
                    self.names.pin += 1;
                    let name = format!("{}{}", if *on { "Pin" } else { "Unpin" }, self.names.pin);
                    self.insert_at_marker(
                        EntryData::Ground {
                            occurrence: *o,
                            grounded: *on,
                            name,
                        },
                        events,
                    )?;
                } else if let Some(x) = self.occurrences.get_mut(o) {
                    x.grounded = *on;
                }
                events.push(DesignEvent::AssemblyStateChanged);
            }
            Op::SetGroundToParent(o, on) => {
                self.known_occurrence(*o)?;
                if let Some(x) = self.occurrences.get_mut(o) {
                    x.ground_to_parent = *on;
                }
                events.push(DesignEvent::AssemblyStateChanged);
            }
            Op::SetSelectable(path, on) => {
                if *on {
                    self.unselectable.remove(path);
                } else {
                    self.unselectable.insert(path.clone());
                }
                events.push(DesignEvent::AssemblyStateChanged);
            }
            Op::SetIsolated(path) => {
                self.isolate(path.as_deref());
                events.push(DesignEvent::AssemblyStateChanged);
                events.push(DesignEvent::DisplayChanged);
            }
            Op::Activate(path) => {
                if !path.is_empty() && self.path_context(path) != Some(ROOT) {
                    return Err(DesignError::internal("activation of an invalid path"));
                }
                self.active.clone_from(path);
                events.push(DesignEvent::AssemblyStateChanged);
            }
            Op::MoveOccurrence { path, target } => self.apply_move(path, target, events)?,
            _ => return Err(DesignError::internal("not an assembly operation")),
        }
        Ok(())
    }

    /// Moves the last occurrence of `path` into the component the last occurrence of
    /// `target` places, keeping its placement in the root's context. The moved
    /// occurrence is replaced by a new one: in a parametric design a cut-and-paste entry
    /// carries it, and the replaced occurrence no longer exists while that entry is live.
    fn apply_move(
        &mut self,
        path: &[u64],
        target: &[u64],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let leaf = *path
            .last()
            .ok_or_else(|| DesignError::internal("move of an empty path"))?;
        let target_leaf = *target
            .last()
            .ok_or_else(|| DesignError::internal("move into an empty path"))?;
        let world = self
            .path_transform(path)
            .ok_or_else(|| DesignError::internal("move of an invalid path"))?;
        let frame = self
            .path_transform(target)
            .ok_or_else(|| DesignError::internal("move into an invalid path"))?;
        let local = matrix::pop_front(&frame, &world)
            .ok_or_else(|| DesignError::internal("the target placement is singular"))?;
        let component = self.occurrences[&leaf].component;
        let holder = self.occurrences[&target_leaf].component;
        let light_bulb = self.occurrences[&leaf].light_bulb;
        let new = self.alloc();
        self.place_instance(new, holder, component, local);
        if let Some(o) = self.occurrences.get_mut(&new) {
            o.light_bulb = light_bulb;
        }
        if self.parametric() {
            self.names.paste += 1;
            let name = format!("CutPaste{}", self.names.paste);
            let previous = self.owner_override.replace(holder);
            let entry = self.insert_at_marker(
                EntryData::MovedOccurrence {
                    occurrence: new,
                    replaces: leaf,
                    name,
                },
                events,
            );
            self.owner_override = previous;
            let entry = entry?;
            if let Some(o) = self.occurrences.get_mut(&new) {
                o.entry = Some(entry);
            }
            if let Some(o) = self.occurrences.get_mut(&leaf) {
                o.moved_by = Some(entry);
            }
            let old_parent = self.occurrences[&leaf].parent;
            self.touch(old_parent);
        } else {
            self.remove_occurrence(leaf, events)?;
        }
        events.push(DesignEvent::OccurrenceAdded {
            occurrence: self.occurrence_key(new),
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::translation;

    #[test]
    fn rigid_placements_are_orthonormal_and_right_handed() {
        assert!(is_rigid(&IDENTITY));
        assert!(is_rigid(&translation(1.0, -2.0, 3.0)));
        let mut scaled = IDENTITY;
        scaled[0] = 2.0;
        assert!(!is_rigid(&scaled));
        let mut mirrored = IDENTITY;
        mirrored[0] = -1.0;
        assert!(!is_rigid(&mirrored));
        let mut projective = IDENTITY;
        projective[12] = 0.5;
        assert!(!is_rigid(&projective));
    }

    #[test]
    fn version_suffixes_are_stripped_from_design_names() {
        assert_eq!(strip_version_suffix("Bracket v3"), "Bracket");
        assert_eq!(strip_version_suffix("Bracket v"), "Bracket v");
        assert_eq!(strip_version_suffix("Bracket v3a"), "Bracket v3a");
        assert_eq!(strip_version_suffix("Bracket"), "Bracket");
    }

    #[test]
    fn revision_ids_are_uuid_shaped_and_change_with_the_revision() {
        let a = revision_id("x", 1);
        let b = revision_id("x", 2);
        assert_ne!(a, b);
        assert_eq!(a, revision_id("x", 1));
        assert_eq!(a.len(), 36);
        assert_eq!(a.matches('-').count(), 4);
        assert!(
            a.chars()
                .all(|c| c == '-' || c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
        );
    }
}
