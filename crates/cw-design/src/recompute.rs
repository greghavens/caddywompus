//! The recompute engine (design-structure.md §5 and the recompute sections of the units,
//! expressions, solvers and recompute specification).
//!
//! Nodes are the design parameters and the timeline entries. Edges carry dependency bits:
//! a parameter referenced by another parameter and a model parameter feeding its owning
//! entry ([`DEP_INPUT`]), and recorded entry-to-entry dependencies (any bits; the default
//! is [`DEP_INPUT`]). Each pass follows only the edges whose bits meet its selector's mask.
//!
//! 1. **Sort.** Entries are sorted topologically; a timeline group stands for its members
//!    while sorting and its members are sorted inside it. Ties keep timeline order. A
//!    cycle aborts the operation that would create it.
//! 2. **Propagate edits.** One visited set serves the whole pass. The node list is walked
//!    in order (parameters in evaluation order, then entries in timeline order); every node
//!    that is edited, not suppressed, not disabled, not a zombie and active seeds a
//!    last-in-first-out walk that marks each reached node edited and pushes its
//!    successors whose edge bits intersect the selector mask (selector 6 for edit
//!    propagation). A node already visited from an earlier seed is not expanded again.
//! 3. **Compute.** Parameters first, then the edited entries in sorted order, each between
//!    a pre- and a post-compute hook. Entries the marker rolls back stay edited and are
//!    computed when the marker moves past them. Compute-all marks every node edited
//!    first and reports completion regardless of the entries' health.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashSet};

use cw_features::{Component, FeatureClass, FeatureId};

use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::health::{ComputeStatus, derive_health};
use crate::params::ParamOwner;
use crate::state::{BODY_CLASSES, EntryData, Node, State};
use crate::types::{EntryKey, EntryKind, HealthState};

/// The essential input dependency: parameter edges (a parameter on the parameters it
/// references, an entry on its own parameters) and the default of a recorded
/// entry-to-entry dependency. Every selector follows it.
pub const DEP_INPUT: u16 = 0x0001;
/// An ordering-only dependency: sorting and edit propagation follow it, reorder windows
/// (selector 2) and selectors 3 and 4 do not.
pub const DEP_ORDER_ONLY: u16 = 0x0002;
/// A reference that needs a cached result.
pub const DEP_CACHED_RESULT: u16 = 0x0004;
/// An occurrence reference.
pub const DEP_OCCURRENCE: u16 = 0x0008;
/// A tool body a cut or intersect consumes.
pub const DEP_TOOL_BODY: u16 = 0x0010;
/// The follow-up dependency of a deleted occurrence.
pub const DEP_DELETED_OCCURRENCE: u16 = 0x0020;
/// Bodies moved into a component created from them.
pub const DEP_MOVED_BODIES: u16 = 0x0080;
/// A sculpt tool body or a special fillet/chamfer child input.
pub const DEP_SPECIAL_INPUT: u16 = 0x0100;
/// A local modifier on referenced data.
pub const DEP_LOCAL_MODIFIER: u16 = 0x0200;
/// The previous state of a body this entry changes: reorder windows, selector 3 and the
/// out-of-date check do not follow it.
pub const DEP_PREVIOUS_BODY: u16 = 0x0400;
/// An entry on its owning component: edit propagation and selector 3 do not follow it.
pub const DEP_OWNER_COMPONENT: u16 = 0x1000;
/// An automated-modelling link: sorting and edit propagation do not follow it.
pub const DEP_AUTOMATED_MODELLING: u16 = 0x2000;
/// A bolt-connection successor link.
pub const DEP_BOLT_CONNECTION: u16 = 0x4000;
/// The successor masks of selectors 1 to 6.
pub const SUCCESSOR_SELECTOR_MASKS: [u16; 6] = [0xd7bf, 0x73fd, 0x711d, 0x5001, 0xfbff, 0xcfff];
/// The selector sorting uses.
pub const SORT_SELECTOR: u32 = 1;
/// The selector reorder windows use.
pub const REORDER_SELECTOR: u32 = 2;
/// The selector edit propagation uses.
pub const EDIT_PROPAGATION_SELECTOR: u32 = 6;

/// The successor mask of a selector: selectors 1 to 6 use their table entry, every other
/// selector admits all bits.
#[must_use]
pub const fn supported_dependencies(selector: u32) -> u16 {
    match selector {
        1..=6 => SUCCESSOR_SELECTOR_MASKS[(selector - 1) as usize],
        _ => 0xffff,
    }
}

/// The dependency graph of a state.
#[derive(Debug, Default)]
pub(crate) struct DependencyMap {
    succ: BTreeMap<Node, BTreeMap<Node, u16>>,
}

impl DependencyMap {
    fn add(&mut self, from: Node, to: Node, bits: u16) {
        *self.succ.entry(from).or_default().entry(to).or_insert(0) |= bits;
    }

    /// Builds the graph of `state`.
    pub fn build(state: &State) -> Self {
        let mut map = Self::default();
        for p in state.params.indices() {
            for d in state.params.dependencies(p) {
                map.add(Node::Param(d), Node::Param(p), DEP_INPUT);
            }
            if let Some(owner) = state.param_owner_entry(p) {
                map.add(Node::Param(p), Node::Entry(owner), DEP_INPUT);
            }
        }
        for d in &state.deps {
            map.add(Node::Entry(d.supplier), Node::Entry(d.consumer), d.bits);
        }
        map
    }

    /// The successors of `node` whose edge bits intersect `mask`, in node order.
    pub fn successors(&self, node: Node, mask: u16) -> Vec<Node> {
        self.succ.get(&node).map_or_else(Vec::new, |m| {
            m.iter()
                .filter(|(_, bits)| *bits & mask != 0)
                .map(|(n, _)| *n)
                .collect()
        })
    }
}

impl State {
    /// Whether a node exists.
    fn node_alive(&self, node: Node) -> bool {
        match node {
            Node::Param(i) => self.params.record(i).is_some(),
            Node::Entry(i) => self.entry(i).is_some(),
        }
    }

    /// Whether a node may seed edit propagation: edited, not suppressed, not disabled, not
    /// a zombie, active.
    fn seeds_propagation(&self, node: Node) -> bool {
        if !self.edited.contains(&node) {
            return false;
        }
        match node {
            Node::Param(i) => {
                // A model parameter whose owner was deleted is a zombie.
                !matches!(
                    self.params.record(i).map(|r| &r.owner),
                    Some(ParamOwner::Model { entry: None, .. }) | None
                )
            }
            Node::Entry(i) => self
                .entry(i)
                .is_some_and(|e| !e.suppressed && !self.is_rolled_back(i)),
        }
    }

    /// The entry-level dependency edges (recorded and parameter-induced) whose bits meet
    /// `mask`, as `(supplier, consumer)`.
    fn entry_edges(&self, mask: u16) -> BTreeSet<(u64, u64)> {
        let mut edges = BTreeSet::new();
        for e in &self.entries {
            for s in self.suppliers_with(e.index, mask) {
                edges.insert((s, e.index));
            }
        }
        edges
    }

    /// The health of an entry.
    pub fn entry_health(&self, index: u64) -> HealthState {
        let Some(e) = self.entry(index) else {
            return HealthState::UnknownFeatureHealthState;
        };
        let statuses = self
            .results
            .get(&index)
            .map_or(&[][..], |r| r.statuses.as_slice());
        derive_health(
            !e.is_group(),
            e.suppressed,
            self.is_rolled_back(index),
            statuses,
        )
    }
}

/// Marks every node reached from the qualifying seeds edited (step 2) and returns the
/// visit order. With `parameters_only` the walk neither marks nor expands entries.
pub(crate) fn propagate_edited(state: &mut State, parameters_only: bool) -> Vec<Node> {
    let map = DependencyMap::build(state);
    let mask = supported_dependencies(EDIT_PROPAGATION_SELECTOR);
    let mut visited: HashSet<Node> = HashSet::new();
    let mut order = Vec::new();
    for seed in state.node_list() {
        if !state.seeds_propagation(seed) {
            continue;
        }
        let mut stack = vec![seed];
        while let Some(node) = stack.pop() {
            if !state.node_alive(node) {
                continue;
            }
            if parameters_only && !matches!(node, Node::Param(_)) {
                continue;
            }
            if !visited.insert(node) {
                continue;
            }
            state.edited.insert(node);
            order.push(node);
            stack.extend(map.successors(node, mask));
        }
    }
    order
}

/// Kahn's algorithm over `units` with `edges`; ties go to the smaller key. Returns the
/// order, or the units left on a cycle.
fn kahn(units: &[(usize, u64)], edges: &BTreeSet<(u64, u64)>) -> Result<Vec<u64>, Vec<u64>> {
    let keys: BTreeMap<u64, usize> = units.iter().map(|(k, u)| (*u, *k)).collect();
    let mut indegree: BTreeMap<u64, usize> = units.iter().map(|(_, u)| (*u, 0)).collect();
    let mut succ: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    for (a, b) in edges {
        if a == b || !keys.contains_key(a) || !keys.contains_key(b) {
            continue;
        }
        succ.entry(*a).or_default().push(*b);
        *indegree.entry(*b).or_insert(0) += 1;
    }
    let mut heap: BinaryHeap<Reverse<(usize, u64)>> = indegree
        .iter()
        .filter(|(_, d)| **d == 0)
        .map(|(u, _)| Reverse((keys[u], *u)))
        .collect();
    let mut out = Vec::with_capacity(units.len());
    while let Some(Reverse((_, u))) = heap.pop() {
        out.push(u);
        for v in succ.get(&u).cloned().unwrap_or_default() {
            let d = indegree.get_mut(&v).expect("unit");
            *d -= 1;
            if *d == 0 {
                heap.push(Reverse((keys[&v], v)));
            }
        }
    }
    if out.len() == units.len() {
        Ok(out)
    } else {
        Err(indegree
            .into_iter()
            .filter(|(_, d)| *d > 0)
            .map(|(u, _)| u)
            .collect())
    }
}

/// Step 1: the entries (groups excluded) in dependency order, with groups standing for
/// their members. `Err` lists the entries on a cycle.
pub(crate) fn sort_entries(state: &State) -> Result<Vec<u64>, Vec<u64>> {
    let edges = state.entry_edges(supported_dependencies(SORT_SELECTOR));
    let unit_of = |index: u64| -> u64 {
        state
            .entry(index)
            .and_then(|e| e.parent_group)
            .filter(|g| state.entry(*g).is_some())
            .unwrap_or(index)
    };
    let mut units: Vec<(usize, u64)> = Vec::new();
    let mut members: BTreeMap<u64, Vec<(usize, u64)>> = BTreeMap::new();
    for (pos, e) in state.entries.iter().enumerate() {
        if e.is_group() {
            continue;
        }
        let u = unit_of(e.index);
        if !units.iter().any(|(_, x)| *x == u) {
            let key = state.pos(u).unwrap_or(pos);
            units.push((key, u));
        }
        members.entry(u).or_default().push((pos, e.index));
    }
    let unit_edges: BTreeSet<(u64, u64)> = edges
        .iter()
        .map(|(a, b)| (unit_of(*a), unit_of(*b)))
        .filter(|(a, b)| a != b)
        .collect();
    let order = kahn(&units, &unit_edges).map_err(|cycle| {
        cycle
            .into_iter()
            .flat_map(|u| members.get(&u).cloned().unwrap_or_default())
            .map(|(_, i)| i)
            .collect::<Vec<u64>>()
    })?;
    let mut out = Vec::new();
    for u in order {
        let m = members.get(&u).cloned().unwrap_or_default();
        if m.len() == 1 {
            out.push(m[0].1);
            continue;
        }
        let inner: BTreeSet<(u64, u64)> = edges
            .iter()
            .filter(|(a, b)| m.iter().any(|(_, x)| x == a) && m.iter().any(|(_, x)| x == b))
            .copied()
            .collect();
        out.extend(kahn(&m, &inner)?);
    }
    Ok(out)
}

/// Whether recording `supplier -> consumer` would close a cycle.
pub(crate) fn would_cycle(state: &State, supplier: u64, consumer: u64) -> bool {
    if supplier == consumer {
        return true;
    }
    let edges = state.entry_edges(u16::MAX);
    let mut stack = vec![consumer];
    let mut seen = BTreeSet::new();
    while let Some(n) = stack.pop() {
        if n == supplier {
            return true;
        }
        if seen.insert(n) {
            stack.extend(edges.iter().filter(|(a, _)| *a == n).map(|(_, b)| *b));
        }
    }
    false
}

/// What a compute sees of one entry.
#[derive(Debug)]
pub struct ComputeInput<'a> {
    /// The entry.
    pub entry: EntryKey,
    /// What it is.
    pub kind: EntryKind,
    /// Its name.
    pub name: &'a str,
    /// Its model parameters' roles and values (internal units), in creation order.
    pub parameters: &'a [(String, f64)],
    /// The root component of the feature layer.
    pub component: &'a Component,
    /// The feature, for feature entries.
    pub feature: Option<FeatureId>,
    /// The bodies a base feature holds (0 for every other entry and for an empty base
    /// feature).
    pub held_bodies: u32,
    /// The health identifiers of the references the entry lost when a supplier was
    /// deleted. The engine reports each as an error status whatever the compute returns.
    pub lost_references: &'a [&'static str],
}

/// What a compute reports for one entry.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ComputeOutput {
    /// The status codes (empty when healthy).
    pub statuses: Vec<ComputeStatus>,
    /// The bodies the entry produces.
    pub bodies: u32,
    /// The size box of each body it produces, in the order of the bodies, in the space
    /// of the component the entry belongs to (cm). A body without a box has no known
    /// size.
    pub extents: Vec<BodyExtent>,
    /// The solid of each body it produces, in the order of the bodies, in the space of the
    /// component the entry belongs to. A missing or empty solid is unknown: mass
    /// properties and interference skip the body.
    pub solids: Vec<crate::properties::solid::BodySolid>,
    /// The exact B-Rep body of each body, in the order of the bodies, when the compute
    /// has one; mass properties prefer it to the body's solid.
    pub breps: Vec<Option<cw_brep::BRepBody>>,
    /// The naming tag of each face and edge of each body, in the order of the bodies, when
    /// the compute tracks them. The modelling layer applies the tag rules of splitting
    /// and merging (`cw_pim::topology::AttributeSet::split_owner` and `merge_owner_into`)
    /// before it reports them: the pieces of a split face carry copies of its tag, and a
    /// merged face carries the merged tag. Attributes on faces and edges follow these
    /// tags; a body without them is named by its body and entity ids alone.
    pub naming: Vec<Vec<EntityNaming>>,
}

/// The naming tag of one face or edge of a body.
#[derive(Clone, Debug, PartialEq)]
pub struct EntityNaming {
    /// True for an edge, false for a face.
    pub edge: bool,
    /// The entity's id in the body.
    pub id: u32,
    /// Its naming tag.
    pub tag: cw_pim::tags::GenericTagAttribDef,
}

/// An axis-aligned box around a body (cm).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyExtent {
    /// The minimum corner.
    pub min: [f64; 3],
    /// The maximum corner.
    pub max: [f64; 3],
}

impl BodyExtent {
    /// The length of the box diagonal (cm).
    #[must_use]
    pub fn diagonal(&self) -> f64 {
        (0..3)
            .map(|k| (self.max[k] - self.min[k]).powi(2))
            .sum::<f64>()
            .sqrt()
    }
}

/// The value of a parameter role, when the entry has it.
fn role_value(parameters: &[(String, f64)], role: &str) -> Option<f64> {
    parameters.iter().find(|(r, _)| r == role).map(|(_, v)| *v)
}

/// The per-entry compute and its hooks. The geometry compute of each feature class plugs
/// in here; the design layer orders, gates and records the computes.
pub trait FeatureComputer {
    /// Computes one entry.
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput;

    /// Runs before an entry's compute.
    fn pre_compute(&mut self, _entry: EntryKey) {}

    /// Runs after an entry's compute with its output.
    fn post_compute(&mut self, _entry: EntryKey, _output: &ComputeOutput) {}
}

/// The built-in compute: one body for the body-adding classes, the held bodies for a
/// base feature, none otherwise. Parameter values are always finite here: the parameter
/// table refuses an expression whose result is not finite, and a dependent whose
/// re-evaluation is not finite keeps its last value.
#[derive(Clone, Copy, Debug, Default)]
pub struct DefaultComputer;

impl FeatureComputer for DefaultComputer {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        let mut out = ComputeOutput::default();
        match input.kind {
            EntryKind::Feature(FeatureClass::BaseFeature) => out.bodies = input.held_bodies,
            EntryKind::Feature(class) if BODY_CLASSES.contains(&class) => out.bodies = 1,
            _ => {}
        }
        // The primitives' sizes follow from their parameters: a box spans its three
        // distances, a cylinder its diameter across and its height along Z.
        let p = input.parameters;
        match input.kind {
            EntryKind::Feature(FeatureClass::Box) => {
                if let (Some(x), Some(y), Some(z)) = (
                    role_value(p, "DistanceX"),
                    role_value(p, "DistanceY"),
                    role_value(p, "DistanceZ"),
                ) {
                    out.extents.push(BodyExtent {
                        min: [0.0; 3],
                        max: [x.abs(), y.abs(), z.abs()],
                    });
                    // A box is exactly its extent.
                    out.solids.push(crate::properties::solid::BodySolid::cuboid(
                        [0.0; 3],
                        [x.abs(), y.abs(), z.abs()],
                    ));
                    out.breps.push(crate::properties::brep::solid_body(
                        &crate::properties::solid::BodySolid::cuboid(
                            [0.0; 3],
                            [x.abs(), y.abs(), z.abs()],
                        ),
                    ));
                }
            }
            EntryKind::Feature(FeatureClass::Cylinder) => {
                if let (Some(h), Some(d)) = (role_value(p, "Height"), role_value(p, "Diameter")) {
                    let r = d.abs() / 2.0;
                    out.extents.push(BodyExtent {
                        min: [-r, -r, 0.0],
                        max: [r, r, h.abs()],
                    });
                    // The exact cylinder: its axis is Z, its base at the origin.
                    out.breps.push(
                        cw_brep::TemporaryBRepManager::get()
                            .create_cylinder_or_cone(
                                cw_math::Point3::new(0.0, 0.0, 0.0),
                                r,
                                cw_math::Point3::new(0.0, 0.0, h.abs()),
                                r,
                            )
                            .ok(),
                    );
                }
            }
            _ => {}
        }
        out
    }
}

/// Computes the edited entries the marker does not roll back, in sorted order.
fn compute_edited(
    state: &mut State,
    computer: &mut dyn FeatureComputer,
    events: &mut Vec<DesignEvent>,
) -> DesignResult<()> {
    events.push(DesignEvent::ComputeStarted);
    state.last_computed.clear();
    // Parameters first: the table settles every value in evaluation order.
    state.params.recompute_all();
    state.write_through();
    state.edited.retain(|n| !matches!(n, Node::Param(_)));
    let order = sort_entries(state).map_err(|cycle| {
        let names: Vec<String> = cycle
            .iter()
            .filter_map(|i| state.entry(*i).map(|e| state.entry_name(e)))
            .collect();
        DesignError::bad_call(format!("circular dependency between {}", names.join(", ")))
    })?;
    for index in order {
        if !state.edited.contains(&Node::Entry(index)) || state.is_rolled_back(index) {
            continue;
        }
        let Some(entry) = state.entry(index).cloned() else {
            continue;
        };
        if entry.suppressed {
            // A suppressed entry is not computed; unsuppressing marks it edited again.
            state.edited.remove(&Node::Entry(index));
            continue;
        }
        if matches!(entry.data, EntryData::Assembly { .. }) {
            // Assembly entries compute after the rest, in timeline order.
            continue;
        }
        let parameters = state.entry_parameters(index);
        let name = state.entry_name(&entry);
        let key = state.entry_key(index);
        let feature = match entry.data {
            EntryData::Feature { fid, .. } => Some(fid),
            _ => None,
        };
        let lost = state
            .lost_references
            .get(&index)
            .cloned()
            .unwrap_or_default();
        if matches!(entry.data, EntryData::Sketch { .. }) {
            state.follow_sketch_plane(index);
        }
        computer.pre_compute(key);
        let started = std::time::Instant::now();
        let construction = matches!(entry.data, EntryData::Construction { .. });
        let ucs = matches!(entry.data, EntryData::Ucs);
        let output = if ucs {
            // A coordinate system places itself from its definition; a placement that
            // cannot be made keeps the last good one with an error.
            state.compute_ucs(index)
        } else if construction {
            // Construction geometry is the design layer's own: its definition is
            // evaluated here, and a lost input leaves a warning, not an error.
            state.compute_construction(index, &lost)
        } else {
            computer.compute(&ComputeInput {
                entry: key,
                kind: entry.kind(),
                name: &name,
                parameters: &parameters,
                component: &state.component,
                feature,
                held_bodies: state.held_bodies.get(&index).copied().unwrap_or(0),
                lost_references: &lost,
            })
        };
        let seconds = started.elapsed().as_secs_f64();
        let mut output = output;
        // An entry that lost an input fails: one error per lost reference, no bodies.
        for identifier in lost.iter().filter(|_| !construction) {
            if !output
                .statuses
                .iter()
                .any(|st| st.identifier == *identifier)
            {
                output.statuses.push(ComputeStatus::error(*identifier));
            }
        }
        if !lost.is_empty() {
            output.bodies = 0;
            output.extents.clear();
            output.solids.clear();
            output.breps.clear();
            output.naming.clear();
        }
        computer.post_compute(key, &output);
        let r = state.results.entry(index).or_default();
        r.statuses = output.statuses;
        r.bodies = output.bodies;
        r.extents = output.extents;
        r.solids = output.solids;
        r.breps = output.breps;
        r.naming = output.naming;
        r.values = parameters;
        r.computations += 1;
        r.compute_seconds = seconds;
        state.last_computed.push(index);
        state.edited.remove(&Node::Entry(index));
        events.push(DesignEvent::EntryComputed {
            entry: key,
            health: state.entry_health(index),
        });
    }
    state.refresh_assemblies(events);
    events.push(DesignEvent::ComputeFinished);
    Ok(())
}

/// The recompute after a change: propagate the edits, then compute what they reached.
pub(crate) fn compute_minimum(
    state: &mut State,
    computer: &mut dyn FeatureComputer,
    events: &mut Vec<DesignEvent>,
) -> DesignResult<()> {
    if !state.parametric() {
        state.edited.clear();
        return Ok(());
    }
    crate::sketch_geometry::drive_sketch_dimensions(state);
    propagate_edited(state, false);
    compute_edited(state, computer, events)
}

/// The smallest compute time a cluster is given, in seconds.
const MIN_CLUSTER_SECONDS: f64 = 0.0001;

/// The compute time of one parallel cluster: the last compute times of its live
/// entries (not suppressed, not rolled back), at least [`MIN_CLUSTER_SECONDS`].
fn cluster_seconds(state: &State, entries: &[u64]) -> f64 {
    let total: f64 = entries
        .iter()
        .filter(|i| !state.is_rolled_back(**i) && state.entry(**i).is_some_and(|e| !e.suppressed))
        .filter_map(|i| state.results.get(i))
        .map(|r| r.compute_seconds)
        .sum();
    total.max(MIN_CLUSTER_SECONDS)
}

/// The predicted serial and parallel compute times, in seconds, from the last compute
/// times, with `cores` workers. The entries are grouped into parallel clusters, one per
/// component that owns features; every feature of this design belongs to the root
/// component, so there is one cluster. The serial time is the sum of the cluster
/// times. With fewer than two cores the parallel time equals the serial time;
/// otherwise the clusters are scheduled on the cores as their predecessors finish,
/// and the parallel time is when the last one finishes. `None` for a direct design.
pub(crate) fn compute_time_in_theory(state: &State, cores: usize) -> Option<(f64, f64)> {
    if !state.parametric() {
        return None;
    }
    let entries: Vec<u64> = state.entries.iter().map(|e| e.index).collect();
    let clusters: Vec<f64> = if entries.is_empty() {
        Vec::new()
    } else {
        vec![cluster_seconds(state, &entries)]
    };
    let serial: f64 = clusters.iter().sum();
    if cores < 2 {
        return Some((serial, serial));
    }
    // One cluster per component and no dependencies between them: each core takes the
    // next cluster as soon as it is free.
    let mut finish = vec![0.0_f64; cores];
    for time in &clusters {
        let slot = finish
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map_or(0, |(i, _)| i);
        finish[slot] += time;
    }
    let parallel = finish.iter().copied().fold(0.0, f64::max);
    Some((serial, parallel))
}

/// Compute all: every node is marked edited (the dependency map is rebuilt on every
/// pass), cycles are checked, and every live entry is computed. Returns true when the
/// compute ran to completion, whatever the entries' health, and false without an error
/// when a dependency cycle stops it; a direct design skips the compute and reports true.
pub(crate) fn compute_all(
    state: &mut State,
    computer: &mut dyn FeatureComputer,
    events: &mut Vec<DesignEvent>,
) -> bool {
    if !state.parametric() {
        return true;
    }
    crate::sketch_geometry::drive_sketch_dimensions(state);
    for node in state.node_list() {
        state.edited.insert(node);
    }
    compute_edited(state, computer, events).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selector_masks_filter_edge_bits() {
        assert_eq!(supported_dependencies(6), 0xcfff);
        assert_eq!(supported_dependencies(1), 0xd7bf);
        assert_eq!(supported_dependencies(0), 0xffff);
        assert_eq!(supported_dependencies(7), 0xffff);
        let m = supported_dependencies(EDIT_PROPAGATION_SELECTOR);
        for bits in [0x1000u16, 0x2000, 0x3000] {
            assert_eq!(bits & m, 0, "{bits:#x}");
        }
        assert_ne!(0x3001 & m, 0);
        // Edit propagation follows the input bit and ordering-only dependencies.
        assert_ne!(m & DEP_INPUT, 0);
        assert_ne!(m & DEP_ORDER_ONLY, 0);
        assert_eq!(m & DEP_OWNER_COMPONENT, 0);
        assert_eq!(m & DEP_AUTOMATED_MODELLING, 0);
        // Every selector follows the input bit; reorder windows and selectors 3 and 4 do
        // not follow ordering-only dependencies; sorting does.
        for s in 1..=6 {
            assert_ne!(supported_dependencies(s) & DEP_INPUT, 0);
        }
        for s in 2..=4 {
            assert_eq!(supported_dependencies(s) & DEP_ORDER_ONLY, 0);
        }
        assert_ne!(supported_dependencies(SORT_SELECTOR) & DEP_ORDER_ONLY, 0);
        let reorder = supported_dependencies(REORDER_SELECTOR);
        assert_eq!(reorder & DEP_PREVIOUS_BODY, 0);
        assert_eq!(supported_dependencies(5) & DEP_PREVIOUS_BODY, 0);
        assert_eq!(
            supported_dependencies(SORT_SELECTOR) & DEP_AUTOMATED_MODELLING,
            0
        );
    }

    #[test]
    fn kahn_breaks_ties_by_key_and_reports_cycles() {
        let units = [(0, 10), (1, 11), (2, 12)];
        let edges: BTreeSet<(u64, u64)> = [(12, 10)].into_iter().collect();
        assert_eq!(kahn(&units, &edges).unwrap(), vec![11, 12, 10]);
        let cyc: BTreeSet<(u64, u64)> = [(10, 11), (11, 10)].into_iter().collect();
        assert_eq!(kahn(&units, &cyc).unwrap_err(), vec![10, 11]);
    }
}
