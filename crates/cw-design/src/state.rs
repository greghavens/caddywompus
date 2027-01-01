//! The materialized design state and the application of history operations to it.
//!
//! [`State::apply`] is the only writer of design state. It is deterministic: the same
//! seed and the same operations always give the same state, which is what undo, redo
//! and reload rely on. Validation that decides an API member's error code happens in the
//! API layer before an operation is built; `apply` still refuses an operation the state
//! cannot take, and the caller then rebuilds from history so a failed transaction leaves
//! nothing behind.
//!
//! The root component of the feature layer is kept in step with the timeline: its
//! feature nodes follow the timeline order of the feature entries, and its marker sits
//! before the first feature the design marker rolls back.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::{Mutex, OnceLock};

use cw_features::{Component, FeatureClass, FeatureId, role_units};
use cw_units::{ComplexUnit, DistanceUnits, MassUnits, UnitContext, UnitSystem};

use crate::components::{
    ComponentData, NewComponentKind, ROOT, UNSAVED_ROOT_NAME, fallback_component_id,
};
use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::groups::BrowserGroup;
use crate::health::ComputeStatus;
use crate::journal::{BulbTarget, Op, Seed};
use crate::params::{ParamOwner, ParamStore, request_error};
use crate::recompute::BodyExtent;
use crate::types::{
    DesignIntent, DesignType, EntryKey, EntryKind, OccurrenceKey, ParamKey, SketchDimensionKind,
    Transform, feature_class_from_index,
};
use crate::units::DesignUnits;

/// A node of the dependency graph: a parameter or a timeline entry, by index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) enum Node {
    /// A parameter.
    Param(u64),
    /// A timeline entry.
    Entry(u64),
}

/// What a timeline entry holds.
#[derive(Clone, Debug)]
pub(crate) enum EntryData {
    /// A feature of the root component.
    Feature {
        /// The feature in the root component.
        fid: FeatureId,
        /// Its class.
        class: FeatureClass,
    },
    /// A sketch.
    Sketch {
        /// The sketch name.
        name: String,
        /// Its light bulb.
        light_bulb: bool,
    },
    /// The creation of an occurrence.
    Occurrence {
        /// The occurrence index.
        occurrence: u64,
    },
    /// An occurrence moved into another component (cut and paste): the entry carries
    /// the new occurrence; the moved one no longer exists while the entry is live.
    MovedOccurrence {
        /// The new occurrence.
        occurrence: u64,
        /// The occurrence it replaces.
        replaces: u64,
        /// The entry's name.
        name: String,
    },
    /// The grounding or ungrounding of a top-level occurrence.
    Ground {
        /// The occurrence.
        occurrence: u64,
        /// The new grounded state.
        grounded: bool,
        /// The entry's name.
        name: String,
    },
    /// A position snapshot.
    Snapshot {
        /// The snapshot name.
        name: String,
        /// The captured placements, by occurrence index.
        captured: Vec<(u64, Transform)>,
        /// The captured position overrides, by occurrence path.
        paths: Vec<(Vec<u64>, Transform)>,
    },
    /// A user coordinate system feature; its record is in the construction store under
    /// the same index.
    Ucs,
    /// A construction plane, axis or point feature; its record is in the construction
    /// store under the same index.
    Construction {
        /// The kind.
        kind: crate::construction::ConstructionKind,
    },
    /// An assembly object (joint origin, joint, as-built joint, rigid group, motion link,
    /// tangent relationship or assembly constraint set); its record is in the assembly
    /// store under the same index.
    Assembly {
        /// The kind.
        kind: crate::assemblies::store::AssemblyKind,
    },
    /// A timeline group.
    Group {
        /// The group name.
        name: String,
        /// The grouped entries in timeline order: collected at creation, kept through
        /// reorders, joined by an entry moved between two members, left when deleted.
        members: Vec<u64>,
        /// Whether the group is collapsed.
        collapsed: bool,
    },
}

/// One timeline entry.
#[derive(Clone, Debug)]
pub(crate) struct Entry {
    /// The design-local index.
    pub index: u64,
    /// The content.
    pub data: EntryData,
    /// The suppression flag.
    pub suppressed: bool,
    /// The group whose expanded/collapsed state decides whether the entry is shown.
    pub parent_group: Option<u64>,
    /// The component the entry belongs to (the component active when it was created).
    pub component: u64,
}

impl Entry {
    /// The public kind.
    pub fn kind(&self) -> EntryKind {
        match &self.data {
            EntryData::Feature { class, .. } => EntryKind::Feature(*class),
            EntryData::Sketch { .. } => EntryKind::Sketch,
            EntryData::Occurrence { .. } | EntryData::MovedOccurrence { .. } => {
                EntryKind::Occurrence
            }
            EntryData::Ground { .. } => EntryKind::Ground,
            EntryData::Snapshot { .. } => EntryKind::Snapshot,
            EntryData::Group { .. } => EntryKind::Group,
            EntryData::Construction { kind } => EntryKind::Construction(*kind),
            EntryData::Ucs => EntryKind::UserCoordinateSystem,
            EntryData::Assembly { kind } => EntryKind::Assembly(*kind),
        }
    }

    /// Whether the entry is a timeline group.
    pub fn is_group(&self) -> bool {
        matches!(self.data, EntryData::Group { .. })
    }
}

/// An occurrence: one placement of a component inside another component.
#[derive(Clone, Debug)]
pub(crate) struct Occurrence {
    /// The component that holds the occurrence.
    pub parent: u64,
    /// The component the occurrence places.
    pub component: u64,
    /// The instance number (the `N` of `<component>:N`).
    pub instance: u64,
    /// The placement relative to the holding component at creation (or the baked
    /// placement in a direct design).
    pub base: Transform,
    /// A moved placement not yet captured by a snapshot.
    pub pending: Option<Transform>,
    /// The occurrence's light bulb.
    pub light_bulb: bool,
    /// The entry that created it (parametric designs).
    pub entry: Option<u64>,
    /// The entry that moved it into another component: while that entry is live the
    /// occurrence does not exist.
    pub moved_by: Option<u64>,
    /// Whether it is grounded (top-level occurrences).
    pub grounded: bool,
    /// Whether it is grounded to its parent.
    pub ground_to_parent: bool,
}

/// A body of a direct design.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct DirectBody {
    /// The index of the feature or history entry that produced it.
    pub source: u64,
    /// Its position among the bodies of its source.
    pub ordinal: u32,
    /// The component that owns it.
    pub component: u64,
    /// Its size box, when known.
    pub extent: Option<BodyExtent>,
}

/// A body that exists at the current marker.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BodyRecord {
    /// The index of the entry or direct feature that produced it.
    pub source: u64,
    /// Its position among the bodies of its source.
    pub ordinal: u32,
    /// The component that owns it.
    pub component: u64,
    /// Its size box, when known.
    pub extent: Option<BodyExtent>,
}

/// A recorded dependency between two entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Dependency {
    /// The supplying entry.
    pub supplier: u64,
    /// The consuming entry.
    pub consumer: u64,
    /// The dependency bits.
    pub bits: u16,
}

/// The settled compute result of one entry.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct EntryResult {
    /// The status codes of the last compute.
    pub statuses: Vec<ComputeStatus>,
    /// The values of the entry's parameters at the last compute, by role.
    pub values: Vec<(String, f64)>,
    /// The bodies the entry produced.
    pub bodies: u32,
    /// The size box of each body, when the compute reported one.
    pub extents: Vec<crate::recompute::BodyExtent>,
    /// The solid of each body, when the compute reported one (empty when unknown).
    pub solids: Vec<crate::properties::solid::BodySolid>,
    /// The exact B-Rep body of each body, when the compute reported one.
    pub breps: Vec<Option<cw_brep::BRepBody>>,
    /// The naming tags of the faces and edges of each body, when the compute reported them.
    pub naming: Vec<Vec<crate::recompute::EntityNaming>>,
    /// How many times the entry was computed.
    pub computations: u64,
    /// The wall-clock seconds the last compute of the entry took.
    pub compute_seconds: f64,
}

/// The running numbers of default names.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct NameCounters {
    pub sketch: u64,
    pub component: u64,
    pub snapshot: u64,
    pub group: u64,
    /// The design-wide counter of paste-instance entries.
    pub paste: u64,
    /// The design-wide counter of grounding entries.
    pub pin: u64,
}

/// The materialized design.
#[derive(Debug)]
pub(crate) struct State {
    pub uid: u64,
    pub design_type: DesignType,
    pub intent: DesignIntent,
    pub has_experience: bool,
    pub modeling_in_assembly: bool,
    pub units: DesignUnits,
    pub visibility: [bool; 10],
    /// The ground plane offset (cm) in single precision; adaptive mode is an offset of 0.
    pub ground_offset: f32,
    pub component: Component,
    /// The timeline nodes in timeline order (empty in a direct design).
    pub entries: Vec<Entry>,
    /// The flattened marker: nodes before it are live, nodes at or after it are rolled
    /// back; `entries.len()` is the end.
    pub marker: usize,
    /// The features of a direct design.
    pub direct_features: Vec<FeatureId>,
    /// Bodies kept from a deleted history or a direct design.
    pub baked_bodies: u32,
    /// The bodies of a direct design, in creation order: one per body-adding direct
    /// feature, and the bodies a deleted history left behind.
    pub direct_bodies: Vec<DirectBody>,
    /// Shapes detached from the timeline, keyed by their live body handles.
    pub frozen: BTreeMap<(u64, u32), cw_brep::BRepBody>,
    /// Control nets whose solids have not been modified downstream.
    pub frozen_forms: BTreeMap<(u64, u32), crate::forms::FormBodyData>,
    /// The owning component and size of each body a base feature holds, by entry index.
    pub held_owners: HashMap<u64, Vec<(u64, Option<BodyExtent>)>>,
    /// Body light bulbs that are off or were set, by (source, ordinal); a body without
    /// an entry is on.
    pub body_bulbs: BTreeMap<(u64, u32), bool>,
    /// The bodies a base feature holds, by entry index (the base feature that wraps the
    /// bodies of a direct design when it becomes parametric). An empty base feature has
    /// none.
    pub held_bodies: HashMap<u64, u32>,
    /// The health identifiers of the references each entry lost when a supplier was
    /// deleted, by entry index.
    pub lost_references: BTreeMap<u64, Vec<&'static str>>,
    pub params: ParamStore,
    /// The last parameter number consumed.
    pub param_counter: u64,
    pub occurrences: BTreeMap<u64, Occurrence>,
    /// The components, by index; the root component is [`ROOT`].
    pub components: BTreeMap<u64, ComponentData>,
    /// The active edit target: the occurrence path of the active occurrence, empty when
    /// the root component is active.
    pub active: Vec<u64>,
    /// The component new entries belong to while a paste writes its entries.
    pub owner_override: Option<u64>,
    /// The isolated occurrence path (relative to the root).
    pub isolated: Option<Vec<u64>>,
    /// The paths the isolation switched off.
    pub isolation_hidden: Vec<Vec<u64>>,
    /// Position overrides of occurrence paths, held by the root component.
    pub path_overrides: BTreeMap<Vec<u64>, Transform>,
    /// Position overrides of occurrence paths moved since the last snapshot (parametric
    /// designs).
    pub pending_paths: BTreeMap<Vec<u64>, Transform>,
    /// The name the root component reads as (the document's name).
    pub root_name: String,
    /// The browser groups, by index.
    pub browser_groups: BTreeMap<u64, BrowserGroup>,
    /// The top-level browser groups of each component and family, in order.
    pub top_groups: BTreeMap<(u64, usize), Vec<u64>>,
    /// The last group number of each component and family.
    pub group_counters: BTreeMap<(u64, usize), u64>,
    /// A digest of the operation being applied, mixed into the revisions of the
    /// components it changes.
    pub op_digest: u64,
    /// The number of operations applied.
    pub op_count: u64,
    /// Base body slots and their source geometry in working models.
    pub derived_bodies: Vec<DirectBody>,
    pub derived_solids: BTreeMap<u64, crate::geometry::DerivedSolids>,
    /// The sketch open for editing.
    pub(crate) open_sketch: Option<crate::feature_edit::OpenSketch>,
    /// Local feature inputs.
    pub feature_geometry: BTreeMap<u64, crate::geometry::FeatureGeometry>,
    /// The bodies each feature was given, by what made them. Its geometry names them by
    /// their places, which change with what comes before the feature.
    pub given_bodies: BTreeMap<u64, Vec<Option<(u64, u32)>>>,
    /// The features whose bodies are to be recorded.
    pub ungiven: BTreeSet<u64>,
    /// A process-wide unique number that changes with every applied operation.
    pub revision: u64,
    /// Light bulbs set on occurrence paths through proxies.
    pub path_bulbs: BTreeMap<Vec<u64>, bool>,
    /// The occurrence paths that are not selectable.
    pub unselectable: BTreeSet<Vec<u64>>,
    /// Bodies without history: the bodies of referenced designs and pasted direct
    /// bodies, live while their component exists.
    pub fixed_bodies: Vec<DirectBody>,
    pub deps: Vec<Dependency>,
    pub results: HashMap<u64, EntryResult>,
    /// Nodes edited since their last compute.
    pub edited: BTreeSet<Node>,
    /// The entries the last compute computed, in compute order.
    pub last_computed: Vec<u64>,
    /// Whether nodes that project faces are computed as early as their inputs allow.
    pub compute_earliest_for_project_face: bool,
    pub next_index: u64,
    pub names: NameCounters,
    /// The construction entities.
    pub construction: crate::construction::record::ConstructionStore,
    /// The design analyses.
    pub analyses: crate::analyses::AnalysisStore,
    /// The contact sets and contact-analysis flags.
    pub contacts: crate::assemblies::contact::ContactStore,
    /// The attributes of design objects.
    pub attributes: crate::attributes::AttributeStore,
    /// Materials, appearances and rules.
    pub assets: crate::assets::AssetStore,
    /// The geometry of placed sketches and the profile inputs of features.
    pub sketches: crate::sketch_geometry::SketchStore,
    /// The fillet and chamfer definitions.
    pub(crate) blends: crate::blends::BlendStore,
    /// The named selection sets.
    pub(crate) selection_sets: crate::selection_sets::SelectionSetStore,
    /// The configuration tables.
    pub configs: crate::configurations::table::ConfigStore,
    /// The joint origins, joints, rigid groups, motion links, tangent relationships and
    /// assembly constraint sets.
    pub assemblies: crate::assemblies::store::AssemblyStore,
    /// The solids of bodies without history that were added with one, by source.
    pub direct_solids: BTreeMap<u64, crate::properties::solid::BodySolid>,
    /// The exact B-Rep bodies of bodies without history that were added with one, by
    /// source.
    pub direct_breps: BTreeMap<u64, crate::properties::brep::InlineBrep>,
}

/// Interns a role string for the feature layer, which keeps roles as static strings.
fn intern(role: &str) -> &'static str {
    static POOL: OnceLock<Mutex<HashSet<&'static str>>> = OnceLock::new();
    let pool = POOL.get_or_init(|| Mutex::new(HashSet::new()));
    let mut pool = pool
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some(existing) = pool.get(role) {
        return existing;
    }
    let leaked: &'static str = Box::leak(role.to_owned().into_boxed_str());
    pool.insert(leaked);
    leaked
}

/// The number of a generated `d<n>` name.
fn name_number(name: &str) -> u64 {
    name.strip_prefix('d')
        .and_then(|n| n.parse().ok())
        .unwrap_or(0)
}

/// The canonical text of a unit.
fn unit_text(unit: &ComplexUnit) -> String {
    let mut s = String::new();
    let _ = unit.write_canonical(&mut s);
    s
}

/// The display unit a role's model parameter is created in: the design's default length
/// or angle unit, or no unit for counts and weights.
pub(crate) fn role_display_unit(role: &str, context: &UnitContext) -> String {
    match param_role_units(role) {
        "cm" => unit_text(&context.length),
        "rad" => unit_text(&context.angle),
        _ => String::new(),
    }
}

/// The internal-unit literal of a value for the feature layer's registry.
pub(crate) fn internal_literal(value: f64, role: &str) -> String {
    let units = param_role_units(role);
    if units.is_empty() {
        format!("{value}")
    } else {
        format!("{value} {units}")
    }
}

/// The internal unit of a role: a sketch dimension measures an angle (radians) or a
/// length (centimetres); every other role is the feature layer's.
fn param_role_units(role: &str) -> &'static str {
    if let Some(units) = crate::construction::record::role_internal_unit(role) {
        return units;
    }
    if let Some(units) = crate::assemblies::record::role_unit(role) {
        return units;
    }
    match SketchDimensionKind::of_role(role) {
        Some(kind) if kind.is_angle() => "rad",
        Some(_) => "cm",
        None => role_units(role),
    }
}

/// The health identifier a consumer reports when the supplier an edge with `bits` points
/// at is deleted: a lost tool body, a lost sketch profile, or any other lost entity.
fn lost_reference_identifier(supplier: &EntryData, bits: u16) -> &'static str {
    if bits & crate::recompute::DEP_TOOL_BODY != 0 {
        "BODY_REFERENCE_LOST"
    } else if matches!(supplier, EntryData::Sketch { .. }) {
        "PROFILE_REFERENCE_LOST"
    } else {
        "ENTITY_REFERENCE_LOST"
    }
}

/// The classes whose default compute adds a body. A base feature holds the bodies put
/// into it (none when empty); features that only change existing bodies (fillet,
/// chamfer, hole, draft, thread, face edits) add none.
pub(crate) const BODY_CLASSES: &[FeatureClass] = &[
    FeatureClass::Box,
    FeatureClass::Cylinder,
    FeatureClass::Sphere,
    FeatureClass::Torus,
    FeatureClass::Coil,
    FeatureClass::Extrude,
    FeatureClass::Revolve,
    FeatureClass::Sweep,
    FeatureClass::Loft,
    FeatureClass::Pipe,
    FeatureClass::Form,
    FeatureClass::Thicken,
    FeatureClass::BoundaryFill,
    FeatureClass::Patch,
    FeatureClass::Offset,
    FeatureClass::CopyPasteBodies,
];

impl State {
    /// A fresh state from a seed.
    pub fn new(uid: u64, seed: &Seed) -> Self {
        let units = DesignUnits::for_new_design(&crate::units::DefaultUnitsPreferences::default());
        let units = rebuild_units(units, seed);
        let component = match seed.design_type {
            DesignType::Parametric => Component::new(),
            DesignType::Direct => Component::new_direct(),
        };
        Self {
            uid,
            design_type: seed.design_type,
            intent: seed.intent,
            has_experience: seed.has_experience,
            modeling_in_assembly: false,
            params: ParamStore::new(units.context()),
            units,
            visibility: [true; 10],
            ground_offset: 0.0,
            component,
            entries: Vec::new(),
            marker: 0,
            direct_features: Vec::new(),
            baked_bodies: 0,
            direct_bodies: Vec::new(),
            frozen: BTreeMap::new(),
            frozen_forms: BTreeMap::new(),
            held_owners: HashMap::new(),
            body_bulbs: BTreeMap::new(),
            held_bodies: HashMap::new(),
            lost_references: BTreeMap::new(),
            param_counter: 0,
            occurrences: BTreeMap::new(),
            components: BTreeMap::from([(
                ROOT,
                ComponentData::new(
                    None,
                    fallback_component_id(ROOT),
                    0,
                    NewComponentKind::Local,
                ),
            )]),
            active: Vec::new(),
            owner_override: None,
            isolated: None,
            isolation_hidden: Vec::new(),
            path_overrides: BTreeMap::new(),
            pending_paths: BTreeMap::new(),
            root_name: UNSAVED_ROOT_NAME.to_owned(),
            op_digest: 0,
            op_count: 0,
            derived_bodies: Vec::new(),
            derived_solids: BTreeMap::new(),
            open_sketch: None,
            feature_geometry: BTreeMap::new(),
            given_bodies: BTreeMap::new(),
            ungiven: BTreeSet::new(),
            revision: next_revision(),
            browser_groups: BTreeMap::new(),
            top_groups: BTreeMap::new(),
            group_counters: BTreeMap::new(),
            path_bulbs: BTreeMap::new(),
            unselectable: BTreeSet::new(),
            fixed_bodies: Vec::new(),
            deps: Vec::new(),
            results: HashMap::new(),
            edited: BTreeSet::new(),
            last_computed: Vec::new(),
            compute_earliest_for_project_face: false,
            next_index: 1,
            names: NameCounters::default(),
            construction: crate::construction::record::ConstructionStore::default(),
            analyses: crate::analyses::AnalysisStore::default(),
            contacts: crate::assemblies::contact::ContactStore::default(),
            attributes: crate::attributes::AttributeStore::default(),
            configs: crate::configurations::table::ConfigStore::default(),
            assets: crate::assets::AssetStore::default(),
            sketches: crate::sketch_geometry::SketchStore::default(),
            blends: crate::blends::BlendStore::default(),
            selection_sets: crate::selection_sets::SelectionSetStore::default(),
            assemblies: crate::assemblies::store::AssemblyStore::default(),
            direct_solids: BTreeMap::new(),
            direct_breps: BTreeMap::new(),
        }
    }

    // ------------------------------------------------------------------ keys

    /// The key of entry `index`.
    pub fn entry_key(&self, index: u64) -> EntryKey {
        EntryKey {
            design: self.uid,
            index,
        }
    }

    /// The key of parameter `index`.
    pub fn param_key(&self, index: u64) -> ParamKey {
        ParamKey {
            design: self.uid,
            index,
        }
    }

    /// The key of occurrence `index`.
    pub fn occurrence_key(&self, index: u64) -> OccurrenceKey {
        OccurrenceKey {
            design: self.uid,
            index,
        }
    }

    pub(crate) fn alloc(&mut self) -> u64 {
        let i = self.next_index;
        self.next_index += 1;
        i
    }

    // ------------------------------------------------------------------ lookups

    /// The flattened position of entry `index`.
    pub fn pos(&self, index: u64) -> Option<usize> {
        self.entries.iter().position(|e| e.index == index)
    }

    /// Entry `index`.
    pub fn entry(&self, index: u64) -> Option<&Entry> {
        self.entries.iter().find(|e| e.index == index)
    }

    pub(crate) fn entry_mut(&mut self, index: u64) -> Option<&mut Entry> {
        self.entries.iter_mut().find(|e| e.index == index)
    }

    /// Whether entry `index` sits at or after the marker. A timeline group is rolled back
    /// only when every member is (a group without members follows its own node).
    pub fn is_rolled_back(&self, index: u64) -> bool {
        match self.entry(index).map(|e| &e.data) {
            Some(EntryData::Group { members, .. }) if !members.is_empty() => {
                members.iter().all(|m| self.is_rolled_back(*m))
            }
            _ => self.pos(index).is_some_and(|p| p >= self.marker),
        }
    }

    /// Whether the design is parametric.
    pub fn parametric(&self) -> bool {
        self.design_type == DesignType::Parametric
    }

    /// The display name of an entry.
    pub fn entry_name(&self, entry: &Entry) -> String {
        match &entry.data {
            EntryData::Feature { fid, .. } => self
                .component
                .name(*fid)
                .map(str::to_owned)
                .unwrap_or_default(),
            EntryData::Sketch { name, .. }
            | EntryData::Snapshot { name, .. }
            | EntryData::Group { name, .. }
            | EntryData::MovedOccurrence { name, .. }
            | EntryData::Ground { name, .. } => name.clone(),
            EntryData::Occurrence { occurrence } => {
                self.occurrence_name(*occurrence).unwrap_or_default()
            }
            EntryData::Ucs => self
                .construction
                .ucs
                .records
                .get(&entry.index)
                .map(|r| r.name.clone())
                .unwrap_or_default(),
            EntryData::Construction { .. } => self
                .construction
                .records
                .get(&entry.index)
                .map(|r| r.name.clone())
                .unwrap_or_default(),
            EntryData::Assembly { .. } => self
                .assemblies
                .name(entry.index)
                .map(str::to_owned)
                .unwrap_or_default(),
        }
    }

    /// The placement of an occurrence after the live snapshots and assembly solves,
    /// before pending moves.
    pub fn computed_transform(&self, occurrence: u64) -> Option<Transform> {
        let o = self.occurrences.get(&occurrence)?;
        let mut t = o.base;
        for (pos, e) in self.entries.iter().enumerate() {
            if pos >= self.marker {
                break;
            }
            if e.suppressed {
                continue;
            }
            let captured = match &e.data {
                EntryData::Snapshot { captured, .. } => Some(captured.as_slice()),
                EntryData::Assembly { .. } => self
                    .assemblies
                    .solved
                    .get(&e.index)
                    .map(|x| x.captured.as_slice()),
                _ => None,
            };
            if let Some((_, c)) = captured
                .into_iter()
                .flatten()
                .find(|(o, _)| *o == occurrence)
            {
                t = *c;
            }
        }
        Some(t)
    }

    /// The position override of a path after the live snapshots, before pending moves.
    pub fn captured_override(&self, path: &[u64]) -> Option<Transform> {
        let mut t = self.path_overrides.get(path).copied();
        for (pos, e) in self.entries.iter().enumerate() {
            if pos >= self.marker {
                break;
            }
            if e.suppressed {
                continue;
            }
            let paths = match &e.data {
                EntryData::Snapshot { paths, .. } => Some(paths.as_slice()),
                EntryData::Assembly { .. } => self
                    .assemblies
                    .solved
                    .get(&e.index)
                    .map(|x| x.paths.as_slice()),
                _ => None,
            };
            if let Some((_, c)) = paths
                .into_iter()
                .flatten()
                .find(|(p, _)| p.as_slice() == path)
            {
                t = Some(*c);
            }
        }
        t
    }

    /// The effective position override of a path: a pending one, else the captured one.
    pub fn path_override(&self, path: &[u64]) -> Option<Transform> {
        self.pending_paths
            .get(path)
            .copied()
            .or_else(|| self.captured_override(path))
    }

    /// The name of an occurrence: its component's name, a colon and its instance
    /// number.
    pub fn occurrence_name(&self, occurrence: u64) -> Option<String> {
        let o = self.occurrences.get(&occurrence)?;
        self.components.get(&o.component)?;
        Some(format!(
            "{}:{}",
            self.component_name(o.component),
            o.instance
        ))
    }

    /// Whether an occurrence exists at the current marker: its creation entry is live
    /// and the component that holds it exists.
    pub fn occurrence_live(&self, occurrence: u64) -> bool {
        self.occurrences.get(&occurrence).is_some_and(|o| {
            o.entry.is_none_or(|e| {
                !self.is_rolled_back(e) && self.entry(e).is_none_or(|x| !x.suppressed)
            }) && o.moved_by.is_none_or(|e| self.is_rolled_back(e))
                && (o.parent == ROOT || self.component_live(o.parent))
        })
    }

    /// Whether any live occurrence has a pending placement that differs from its computed
    /// one.
    pub fn has_pending(&self) -> bool {
        self.pending_paths
            .iter()
            .any(|(p, t)| self.path_context(p).is_some() && Some(*t) != self.captured_override(p))
            || self.occurrences.iter().any(|(i, o)| {
                self.occurrence_live(*i)
                    && o.pending
                        .is_some_and(|p| Some(p) != self.computed_transform(*i))
            })
    }

    /// Whether the root component has bodies at the current marker.
    pub fn has_bodies(&self) -> bool {
        if self.baked_bodies > 0 {
            return true;
        }
        if !self.parametric() {
            return self.direct_features.iter().any(|f| {
                self.component
                    .feature(*f)
                    .is_some_and(|f| BODY_CLASSES.contains(&f.class()))
            });
        }
        self.entries.iter().enumerate().any(|(pos, e)| {
            pos < self.marker
                && !e.suppressed
                && self.results.get(&e.index).is_some_and(|r| r.bodies > 0)
        })
    }

    /// The bodies that exist at the current marker, in timeline order (parametric) or
    /// creation order (direct).
    pub fn bodies(&self) -> Vec<BodyRecord> {
        let mut out = self.history_bodies();
        for b in &self.fixed_bodies {
            if self.component_live(b.component) {
                out.push(BodyRecord {
                    source: b.source,
                    ordinal: b.ordinal,
                    component: b.component,
                    extent: b.extent,
                });
            }
        }
        out
    }

    /// The bodies of the timeline (parametric) or of the direct features, without the
    /// bodies that have no history.
    fn history_bodies(&self) -> Vec<BodyRecord> {
        self.history_bodies_before(self.marker)
    }

    pub(crate) fn history_bodies_before(&self, limit: usize) -> Vec<BodyRecord> {
        self.body_replay(limit, |_| false).0
    }

    pub(crate) fn modified_bodies(&self, feature: u64) -> std::collections::BTreeSet<(u64, u32)> {
        self.body_replay(self.marker, |id| id == feature).1
    }

    fn body_replay(
        &self,
        limit: usize,
        track: impl Fn(u64) -> bool,
    ) -> (Vec<BodyRecord>, std::collections::BTreeSet<(u64, u32)>) {
        use crate::geometry::{BodyChange, FeatureGeometry as G};
        let mut touched = std::collections::BTreeSet::new();
        let mut out = Vec::new();
        if !self.parametric() {
            for b in &self.direct_bodies {
                if self.component_live(b.component) {
                    out.push(BodyRecord {
                        source: b.source,
                        ordinal: b.ordinal,
                        component: b.component,
                        extent: b.extent,
                    });
                }
            }
            return (out, touched);
        }
        // A working model starts with the derived bodies. Local changes use
        // slots in that same list, including when a change consumes a source.
        for b in &self.derived_bodies {
            if self.component_live(b.component) {
                out.push(BodyRecord {
                    source: b.source,
                    ordinal: b.ordinal,
                    component: b.component,
                    extent: b.extent,
                });
            }
        }
        let replay = self.built_solids();
        for e in self.entries.iter().take(limit.min(self.marker)) {
            if e.suppressed {
                continue;
            }
            let Some(r) = self.results.get(&e.index) else {
                continue;
            };
            let geometry = self.feature_geometry.get(&e.index);
            let local = |b: &BodyRecord| b.component == e.component;
            match geometry {
                Some(G::ImportedCombine {
                    tools,
                    keep_tools: false,
                    ..
                }) => out.retain(|body| !tools.contains(&body.source)),
                Some(G::ImportedBody(_)) | None
                    if !self.sketches.profile_inputs.contains_key(&e.index) => {}
                _ if let Some(changes) = replay.changes.get(&e.index) => {
                    let mut ordinal = 0;
                    for edit in changes {
                        let position = |slot: usize| {
                            out.iter()
                                .enumerate()
                                .filter(|(_, b)| local(b))
                                .nth(slot)
                                .map(|(pos, _)| pos)
                        };
                        match *edit {
                            BodyChange::Insert(slot) | BodyChange::Instance(slot, _) => {
                                let key = if let BodyChange::Instance(_, id) = *edit {
                                    id
                                } else {
                                    ordinal
                                };
                                let pos = if matches!(edit, BodyChange::Instance(..)) {
                                    out.len()
                                } else {
                                    position(slot).unwrap_or(out.len())
                                };
                                out.insert(
                                    pos,
                                    BodyRecord {
                                        source: e.index,
                                        ordinal: key,
                                        component: e.component,
                                        extent: r.extents.get(key as usize).copied(),
                                    },
                                );
                                ordinal += 1;
                            }
                            BodyChange::Remove(slot) => {
                                if let Some(pos) = position(slot) {
                                    out.remove(pos);
                                }
                            }
                            BodyChange::Modify(slot) if track(e.index) => {
                                if let Some(pos) = position(slot) {
                                    touched.insert((out[pos].source, out[pos].ordinal));
                                }
                            }
                            BodyChange::Modify(_) | BodyChange::BossPoint(..) => {}
                        }
                    }
                    continue;
                }
                _ => {}
            }
            let held = self.held_owners.get(&e.index);
            for k in 0..r.bodies {
                let slot = k as usize;
                let (component, held_extent) = held
                    .and_then(|h| h.get(slot).copied())
                    .unwrap_or((e.component, None));
                if !self.component_live(component) {
                    continue;
                }
                out.push(BodyRecord {
                    source: e.index,
                    ordinal: k,
                    component,
                    extent: r.extents.get(slot).copied().or(held_extent),
                });
            }
        }
        (out, touched)
    }

    /// Whether a body is shown in its component: its own light bulb, the light bulb of
    /// every browser group enclosing it and the component's bodies folder light bulb.
    pub fn body_shown(&self, source: u64, ordinal: u32, component: u64) -> bool {
        self.body_bulb(source, ordinal)
            && self.enclosing_groups_on(crate::journal::GroupMember::Body(source, ordinal))
            && self
                .components
                .get(&component)
                .is_some_and(|c| c.folder_bulb(crate::types::ComponentFolder::Bodies))
    }

    /// A body's light bulb.
    pub fn body_bulb(&self, source: u64, ordinal: u32) -> bool {
        self.body_bulbs
            .get(&(source, ordinal))
            .copied()
            .unwrap_or(true)
    }

    /// The number of components other than the root component.
    pub fn child_component_count(&self) -> usize {
        self.live_components().len() - 1
    }

    // ------------------------------------------------------------------ apply

    fn record_dependency(
        &mut self,
        supplier: u64,
        consumer: u64,
        bits: u16,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if self.entry(supplier).is_none() || self.entry(consumer).is_none() {
            return Err(DesignError::internal("dependency between unknown entries"));
        }
        self.deps.push(Dependency {
            supplier,
            consumer,
            bits,
        });
        self.edited.insert(Node::Entry(consumer));
        events.push(DesignEvent::DependencyAdded {
            supplier: self.entry_key(supplier),
            consumer: self.entry_key(consumer),
        });
        Ok(())
    }

    /// Applies one operation, returning the change events.
    pub fn apply(&mut self, op: &Op) -> DesignResult<Vec<DesignEvent>> {
        let marker_before = self.marker_position();
        let mut events = Vec::new();
        self.op_count += 1;
        self.revision = next_revision();
        self.op_digest = {
            let text = serde_json::to_vec(op).unwrap_or_default();
            let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ self.op_count;
            for b in text {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0000_0100_0000_01b3);
            }
            h
        };
        match op {
            Op::SetDesignType(t) => self.apply_design_type(*t, &mut events)?,
            Op::SetIntent(intent) => {
                let from = self.intent;
                if *intent == DesignIntent::Assembly {
                    // Part to assembly keeps modeling enabled when the root has bodies;
                    // every other route into assembly starts with modeling disabled.
                    self.modeling_in_assembly = from == DesignIntent::Part && self.has_bodies();
                }
                self.intent = *intent;
                self.has_experience = true;
                events.push(DesignEvent::DesignIntentChanged(*intent));
            }
            Op::SetModelingInAssembly(on) => {
                self.modeling_in_assembly = *on;
                events.push(DesignEvent::ModelingInAssemblyChanged(*on));
            }
            Op::CreateCustomUnitSystem => {
                self.units.create_custom();
            }
            Op::SetUnitSystem(v) => {
                let system = UnitSystem::from_api(*v)
                    .ok_or_else(|| DesignError::bad_call("unit system out of range"))?;
                self.units.activate(system);
                self.refresh_context()?;
                events.push(DesignEvent::UnitsChanged);
            }
            Op::SetDistanceUnits(v) => {
                let u = DistanceUnits::from_api(*v)
                    .ok_or_else(|| DesignError::bad_call("distance unit out of range"))?;
                self.units.set_distance(u);
                self.refresh_context()?;
                events.push(DesignEvent::UnitsChanged);
            }
            Op::SetMassUnits(v) => {
                let u = MassUnits::from_api(*v)
                    .ok_or_else(|| DesignError::bad_call("mass unit out of range"))?;
                self.units.set_mass(u);
                self.refresh_context()?;
                events.push(DesignEvent::UnitsChanged);
            }
            Op::SetVisibility(flag, on) => {
                self.visibility[flag.index()] = *on;
                events.push(DesignEvent::DisplayChanged);
            }
            Op::SetAllVisible(on) => {
                self.visibility = [*on; 10];
                events.push(DesignEvent::DisplayChanged);
            }
            Op::SetAdaptiveGround => {
                self.ground_offset = 0.0;
                events.push(DesignEvent::DisplayChanged);
            }
            Op::OffsetGround(delta) => {
                self.ground_offset += *delta;
                events.push(DesignEvent::DisplayChanged);
            }
            Op::AddFeature {
                class,
                roles,
                expressions,
            } => self.apply_add_feature(*class, roles, expressions, &mut events)?,
            Op::AddSketch(name) => {
                let name = match name {
                    Some(n) => n.clone(),
                    None => {
                        self.names.sketch += 1;
                        format!("Sketch{}", self.names.sketch)
                    }
                };
                self.insert_at_marker(
                    EntryData::Sketch {
                        name,
                        light_bulb: true,
                    },
                    &mut events,
                )?;
            }
            Op::SuppressPatternElements { entry, elements } => {
                let Some(crate::geometry::FeatureGeometry::BodyPattern { suppressed, .. }) =
                    self.feature_geometry.get_mut(entry)
                else {
                    return Err(DesignError::bad_call("a solid pattern is required"));
                };
                suppressed.clone_from(elements);
            }
            Op::SetDirectForms {
                component,
                contents,
            } => self.apply_direct_forms(*component, contents)?,
            Op::ChangeForm { entry, contents } => {
                let Some(crate::geometry::FeatureGeometry::Form(records)) =
                    self.feature_geometry.get_mut(entry)
                else {
                    return Err(DesignError::bad_call("expected an editable form"));
                };
                records.clone_from(contents);
            }
            Op::EditCombine {
                entry,
                operation,
                keep_tools,
            } => {
                let Some(crate::geometry::FeatureGeometry::Combine {
                    operation: kind,
                    keep_tools: keep,
                    ..
                }) = self.feature_geometry.get_mut(entry)
                else {
                    return Err(DesignError::bad_call(
                        "the combine feature no longer exists",
                    ));
                };
                *kind = *operation;
                *keep = *keep_tools;
            }
            Op::SetBoss {
                entry,
                spec,
                dimensions,
            } => {
                if !matches!(
                    spec,
                    crate::geometry::FeatureGeometry::Boss { .. }
                        | crate::geometry::FeatureGeometry::SelectedBoss { .. }
                ) {
                    return Err(DesignError::bad_call("expected boss geometry"));
                }
                self.revise_feature_parameters(
                    *entry,
                    FeatureClass::Boss,
                    dimensions,
                    &mut events,
                )?;
                self.given_bodies.remove(entry);
                self.ungiven.insert(*entry);
                self.feature_geometry.insert(*entry, spec.clone());
            }
            Op::SetSheetOperation {
                entry,
                spec,
                dimensions,
            } => {
                use crate::geometry::FeatureGeometry as G;
                let Some(old) = self.feature_geometry.get(entry) else {
                    return Err(DesignError::bad_call("missing sheet operation"));
                };
                if old.sheet_input().map(|s| s.0) != spec.sheet_input().map(|s| s.0) {
                    return Err(DesignError::bad_call("sheet owner changed"));
                }
                match (old, spec, dimensions) {
                    (G::Hem { .. }, G::Hem { .. }, Some(fields)) => self
                        .revise_feature_parameters(
                            *entry,
                            FeatureClass::Hem,
                            fields,
                            &mut events,
                        )?,
                    (
                        G::EdgeFlange { .. } | G::DetailedFlange { .. } | G::ContourFlange { .. },
                        _,
                        Some(fields),
                    ) if old.same_but_places(spec)
                        || matches!(spec, G::DetailedFlange { .. })
                            && crate::sheet_metal::same_flange_inputs(old, spec) =>
                    {
                        self.revise_feature_parameters(
                            *entry,
                            FeatureClass::Flange,
                            fields,
                            &mut events,
                        )?
                    }
                    (G::Unfold { .. }, G::Unfold { .. }, None) => {
                        self.edited.insert(Node::Entry(*entry));
                    }
                    _ => return Err(DesignError::bad_call("invalid sheet definition")),
                }
                self.feature_geometry.insert(*entry, spec.clone());
            }
            Op::SetFlange { entry, spec } => {
                let old = self
                    .feature_geometry
                    .get_mut(entry)
                    .ok_or_else(|| DesignError::bad_call("missing flange"))?;
                if !crate::sheet_metal::same_flange_inputs(old, spec) {
                    return Err(DesignError::bad_call("flange inputs changed"));
                }
                old.clone_from(spec);
            }
            Op::AttachGeometry(geometry) => {
                let index = self
                    .marker
                    .checked_sub(1)
                    .and_then(|at| self.entries.get(at))
                    .filter(|e| matches!(e.data, EntryData::Feature { .. }))
                    .map(|e| e.index)
                    .ok_or_else(|| DesignError::internal("geometry without a new feature"))?;
                self.attach_geometry(index, geometry, &mut events)?;
            }
            Op::RedefineFeature {
                entry,
                class,
                dimensions,
                spec,
            } => {
                let class = feature_class_from_index(*class)
                    .ok_or_else(|| DesignError::internal("unknown feature class"))?;
                self.revise_feature_parameters(*entry, class, dimensions, &mut events)?;
                // The feature consumes only what its new inputs name.
                self.deps
                    .retain(|d| d.consumer != *entry || d.bits != crate::recompute::DEP_INPUT);
                self.lost_references.remove(entry);
                if let Some(geometry) = spec {
                    self.attach_geometry(*entry, geometry, &mut events)?;
                }
            }
            Op::AddSketchDimension {
                sketch,
                kind,
                expression,
            } => {
                self.apply_sketch_dimension(*sketch, *kind, expression, &mut events)?;
            }
            Op::AddOccurrence {
                name,
                transform,
                parent,
                id,
                kind,
                color,
                ground_to_parent,
            } => {
                if !self.component_live(*parent) {
                    return Err(DesignError::internal(
                        "new component in a missing component",
                    ));
                }
                let component = self.alloc();
                let id = id
                    .clone()
                    .unwrap_or_else(|| fallback_component_id(component));
                self.new_component(component, name.clone(), id, *color, kind.clone());
                let occurrence = self.alloc();
                self.place_instance(occurrence, *parent, component, *transform);
                if let Some(o) = self.occurrences.get_mut(&occurrence) {
                    o.ground_to_parent = *ground_to_parent;
                }
                if self.parametric() {
                    let entry =
                        self.insert_at_marker(EntryData::Occurrence { occurrence }, &mut events)?;
                    if let Some(o) = self.occurrences.get_mut(&occurrence) {
                        o.entry = Some(entry);
                    }
                }
                events.push(DesignEvent::OccurrenceAdded {
                    occurrence: self.occurrence_key(occurrence),
                });
            }
            Op::AddDependency {
                supplier,
                consumer,
                bits,
            } => {
                self.record_dependency(*supplier, *consumer, *bits, &mut events)?;
            }
            Op::SetMarker(flat) => {
                if *flat > self.entries.len() {
                    return Err(DesignError::bad_call("marker beyond the timeline"));
                }
                self.marker = *flat;
                self.sync_component_marker();
            }
            Op::Reorder { entry, before } => self.apply_reorder(*entry, *before, &mut events)?,
            Op::DeleteEntries(list) => {
                for index in list {
                    self.delete_entry(*index, &mut events)?;
                }
                self.sync_component_marker();
            }
            Op::BodiesGiven { entry, bodies } => {
                self.ungiven.remove(entry);
                self.given_bodies.insert(*entry, bodies.clone());
            }
            Op::SetPicks { entry, items } => self.set_picks(*entry, items)?,
            Op::DeleteDirectBodies(bodies) => self.remove_direct_bodies(bodies),
            Op::SetSuppressed(list, suppressed) => {
                for index in list {
                    let entry = self
                        .entry(*index)
                        .ok_or_else(|| DesignError::internal("suppress of an unknown entry"))?;
                    if let EntryData::Feature { fid, .. } = entry.data {
                        self.component
                            .set_suppressed(fid, *suppressed)
                            .map_err(|e| DesignError::internal(e.message()))?;
                    }
                    if let Some(e) = self.entry_mut(*index) {
                        e.suppressed = *suppressed;
                    }
                    self.edited.insert(Node::Entry(*index));
                    events.push(DesignEvent::EntrySuppressionChanged {
                        entry: self.entry_key(*index),
                        suppressed: *suppressed,
                    });
                }
            }
            Op::RenameEntry(index, name) => self.apply_rename(*index, name, &mut events)?,
            Op::AddGroup(members) => self.apply_add_group(members, &mut events)?,
            Op::SetGroupCollapsed(group, collapsed) => {
                match self.entry_mut(*group).map(|e| &mut e.data) {
                    Some(EntryData::Group { collapsed: c, .. }) => *c = *collapsed,
                    _ => return Err(DesignError::internal("collapse of a non-group entry")),
                }
                events.push(DesignEvent::GroupChanged {
                    group: self.entry_key(*group),
                });
            }
            Op::Ungroup(group) => {
                let pos = self
                    .pos(*group)
                    .filter(|p| self.entries[*p].is_group())
                    .ok_or_else(|| DesignError::internal("ungroup of a non-group entry"))?;
                self.entries.remove(pos);
                if pos < self.marker {
                    self.marker -= 1;
                }
                for e in &mut self.entries {
                    if e.parent_group == Some(*group) {
                        e.parent_group = None;
                    }
                }
                events.push(DesignEvent::GroupChanged {
                    group: self.entry_key(*group),
                });
            }
            Op::SetOccurrenceTransform(occurrence, t) => {
                let parametric = self.parametric();
                let o = self
                    .occurrences
                    .get_mut(occurrence)
                    .ok_or_else(|| DesignError::internal("move of an unknown occurrence"))?;
                if parametric {
                    o.pending = Some(*t);
                } else {
                    o.base = *t;
                }
                events.push(DesignEvent::PositionsChanged);
            }
            Op::AddSnapshot => {
                let mut captured = Vec::new();
                let live: Vec<u64> = self
                    .occurrences
                    .keys()
                    .copied()
                    .filter(|i| self.occurrence_live(*i))
                    .collect();
                for i in live {
                    if let Some(o) = self.occurrences.get_mut(&i)
                        && let Some(p) = o.pending.take()
                    {
                        captured.push((i, p));
                    }
                }
                self.names.snapshot += 1;
                let name = format!("Position{}", self.names.snapshot);
                let paths: Vec<(Vec<u64>, Transform)> = std::mem::take(&mut self.pending_paths)
                    .into_iter()
                    .collect();
                let snapshot = self.insert_at_marker(
                    EntryData::Snapshot {
                        name,
                        captured,
                        paths,
                    },
                    &mut events,
                )?;
                // Driven joint values are captured with the placements.
                self.capture_pending_values(snapshot);
                events.push(DesignEvent::PositionsChanged);
            }
            Op::RevertPendingSnapshot => {
                for o in self.occurrences.values_mut() {
                    o.pending = None;
                }
                self.pending_paths.clear();
                self.assemblies.pending_values.clear();
                events.push(DesignEvent::PositionsChanged);
            }
            Op::SetLightBulbs(items) => {
                for (target, on) in items {
                    match target {
                        BulbTarget::Construction(i) => {
                            self.construction
                                .records
                                .get_mut(i)
                                .ok_or_else(|| {
                                    DesignError::internal("light bulb of an unknown construction")
                                })?
                                .light_bulb = *on;
                        }
                        BulbTarget::Sketch(i) => match self.entry_mut(*i).map(|e| &mut e.data) {
                            Some(EntryData::Sketch { light_bulb, .. }) => *light_bulb = *on,
                            _ => return Err(DesignError::internal("light bulb of a non-sketch")),
                        },
                        BulbTarget::Occurrence(i) => {
                            self.occurrences
                                .get_mut(i)
                                .ok_or_else(|| {
                                    DesignError::internal("light bulb of an unknown occurrence")
                                })?
                                .light_bulb = *on;
                        }
                        BulbTarget::Body(source, ordinal) => {
                            self.body_bulbs.insert((*source, *ordinal), *on);
                        }
                        BulbTarget::Group(g) => {
                            let component = self
                                .browser_groups
                                .get_mut(g)
                                .ok_or_else(|| {
                                    DesignError::internal("light bulb of an unknown group")
                                })
                                .map(|g| {
                                    g.light_bulb = *on;
                                    g.component
                                })?;
                            self.touch(component);
                        }
                        BulbTarget::FlatPatternLines(c, extent) => {
                            let pattern = self.assets.patterns.get_mut(c).ok_or_else(|| {
                                DesignError::internal("light bulb of a missing flat pattern")
                            })?;
                            if *extent {
                                pattern.extent_lines_hidden = !*on;
                            } else {
                                pattern.centre_lines_hidden = !*on;
                            }
                        }
                    }
                }
                events.push(DesignEvent::DisplayChanged);
            }
            Op::AddUserParameter {
                name,
                source,
                unit,
                comment,
            } => {
                let index = self.alloc();
                // The name allocation consumes one parameter number even though the user
                // parameter keeps its requested name.
                let number = self.burn_number();
                self.params
                    .add_user(index, number, name, source, unit, comment)
                    .map_err(|e| request_error(&e))?;
                self.edited.insert(Node::Param(index));
                events.push(DesignEvent::ParameterAdded {
                    parameter: self.param_key(index),
                    name: name.clone(),
                });
            }
            Op::ModifyParameters(edits) => {
                self.params.modify(edits).map_err(|e| request_error(&e))?;
                for (index, _) in edits {
                    self.edited.insert(Node::Param(*index));
                    events.push(DesignEvent::ParameterChanged {
                        parameter: self.param_key(*index),
                    });
                }
                self.write_through();
            }
            Op::RenameParameter(index, name) => {
                self.params
                    .rename(*index, name)
                    .map_err(|e| request_error(&e))?;
                events.push(DesignEvent::ParameterChanged {
                    parameter: self.param_key(*index),
                });
            }
            Op::SetParameterComment(index, comment) => {
                self.params
                    .set_comment(*index, comment)
                    .map_err(|e| request_error(&e))?;
                events.push(DesignEvent::ParameterChanged {
                    parameter: self.param_key(*index),
                });
            }
            Op::SetParameterFavorite(index, favorite) => {
                self.params
                    .set_favorite(*index, *favorite)
                    .map_err(|e| request_error(&e))?;
                events.push(DesignEvent::ParameterChanged {
                    parameter: self.param_key(*index),
                });
            }
            Op::SetComponentName(..)
            | Op::SetPartNumber(..)
            | Op::SetDescription(..)
            | Op::SetOpacity(..)
            | Op::SetComponentColor(..)
            | Op::SetFolderBulb(..)
            | Op::PasteTree { .. }
            | Op::AddInstance { .. }
            | Op::SetOccurrenceBase(..)
            | Op::DeleteOccurrence(..)
            | Op::SetPathOverride(..)
            | Op::PlacePath(..)
            | Op::SetPathBulb(..)
            | Op::SetGrounded(..)
            | Op::SetGroundToParent(..)
            | Op::SetSelectable(..)
            | Op::SetIsolated(..)
            | Op::Activate(..)
            | Op::MoveOccurrence { .. } => self.apply_assembly(op, &mut events)?,
            Op::AddBrowserGroup { .. }
            | Op::MoveIntoGroup { .. }
            | Op::RenameBrowserGroup(..)
            | Op::DeleteBrowserGroup(..) => self.apply_group_op(op, &mut events)?,
            Op::Construction(c) => self.apply_construction(c, &mut events)?,
            Op::Analysis(a) => self.apply_analysis(a)?,
            Op::Contact(c) => self.apply_contact(c)?,
            Op::Attribute(a) => self.apply_attribute(a)?,
            Op::Config(c) => self.apply_config(c, &mut events)?,
            Op::Asset(a) => self.apply_asset(a)?,
            Op::Sketch(s) => self.apply_sketch_op(s, &mut events)?,
            Op::Blend(b) => self.apply_blend_op(b)?,
            Op::SelectionSet(s) => self.apply_selection_set_op(s)?,
            Op::Assembly(a) => self.apply_assembly_op(a, &mut events)?,
            Op::AddSolidBodies(component, solids) => {
                if !self.components.contains_key(component) {
                    return Err(DesignError::internal("bodies for an unknown component"));
                }
                for solid in solids {
                    let source = self.alloc();
                    self.direct_bodies.push(DirectBody {
                        source,
                        ordinal: 0,
                        component: *component,
                        extent: solid.extent(),
                    });
                    self.direct_solids.insert(source, solid.clone());
                }
                self.touch(*component);
            }
            Op::AddDirectBodies(component, solids) => {
                use crate::properties::brep::DirectSolid;
                if !self.components.contains_key(component) {
                    return Err(DesignError::internal("bodies for an unknown component"));
                }
                for solid in solids {
                    let source = self.alloc();
                    let extent = match solid {
                        DirectSolid::Pieces(s) => s.extent(),
                        DirectSolid::Exact(b) => Some(b.extent()),
                    };
                    self.direct_bodies.push(DirectBody {
                        source,
                        ordinal: 0,
                        component: *component,
                        extent,
                    });
                    match solid {
                        DirectSolid::Pieces(s) => {
                            self.direct_solids.insert(source, s.clone());
                        }
                        DirectSolid::Exact(b) => {
                            self.direct_breps.insert(source, b.clone());
                        }
                    }
                }
                self.touch(*component);
            }
            Op::DeleteParameter(index) => {
                let name = self
                    .params
                    .param(*index)
                    .map(|p| p.name().to_owned())
                    .unwrap_or_default();
                let registry = match self.params.record(*index).map(|r| &r.owner) {
                    Some(ParamOwner::Model { registry, .. }) => *registry,
                    _ => None,
                };
                self.params.delete(*index).map_err(|e| request_error(&e))?;
                if let Some(pid) = registry {
                    self.component.remove_param(pid);
                }
                self.edited.remove(&Node::Param(*index));
                events.push(DesignEvent::ParameterDeleted { name });
            }
        }
        if !matches!(op, Op::Config(_)) {
            self.config_echo();
        }
        let marker_after = self.marker_position();
        if marker_before != marker_after {
            events.push(DesignEvent::MarkerMoved {
                from: marker_before,
                to: marker_after,
            });
        }
        Ok(events)
    }

    /// The component the active edit target refers to.
    pub fn active_component(&self) -> u64 {
        if let Some(c) = self.owner_override {
            return c;
        }
        self.active
            .last()
            .and_then(|o| self.occurrences.get(o))
            .map_or(ROOT, |o| o.component)
    }

    /// Consumes the next parameter number of the root component's counter.
    fn burn_number(&mut self) -> u64 {
        let pid = self.component.allocate_param("UserParameter", "0");
        let number = self
            .component
            .param(pid)
            .map_or(self.param_counter + 1, |p| name_number(p.name()));
        self.component.remove_param(pid);
        self.param_counter = self.param_counter.max(number);
        number
    }

    /// Brings a fresh root component's counter up to the design's counter, so numbers
    /// stay unique across a design-type switch.
    fn catch_up_counter(&mut self) {
        if self.param_counter == 0 {
            return;
        }
        loop {
            let pid = self.component.allocate_param("UserParameter", "0");
            let number = self
                .component
                .param(pid)
                .map_or(u64::MAX, |p| name_number(p.name()));
            self.component.remove_param(pid);
            if number >= self.param_counter {
                // The probe itself consumed `number`; the design's counter follows it.
                self.param_counter = self.param_counter.max(number);
                break;
            }
        }
    }

    /// Rebuilds the parameter table in the units' context.
    fn refresh_context(&mut self) -> DesignResult<()> {
        self.params
            .set_context(self.units.context())
            .map_err(|e| DesignError::internal(format!("unit change: {e}")))
    }

    /// Writes every model parameter's settled value into its feature-layer mirror, so the
    /// feature layer reads the design's values.
    pub fn write_through(&mut self) {
        let indices: Vec<u64> = self.params.indices().collect();
        for index in indices {
            let Some(r) = self.params.record(index) else {
                continue;
            };
            let ParamOwner::Model {
                registry: Some(pid),
                role,
                ..
            } = &r.owner
            else {
                continue;
            };
            let (pid, role) = (*pid, role.clone());
            if let Some(v) = self.params.value(index)
                && let Some(p) = self.component.param_mut(pid)
            {
                p.set_expression(&internal_literal(v, &role));
            }
        }
    }

    /// Inserts a new entry at the marker; the marker then sits after it, so the new entry
    /// is live. Returns the entry index.
    pub(crate) fn insert_at_marker(
        &mut self,
        data: EntryData,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<u64> {
        if !self.parametric() {
            return Err(DesignError::internal("timeline entry in a direct design"));
        }
        let index = self.alloc();
        let entry = Entry {
            index,
            data,
            suppressed: false,
            parent_group: None,
            component: self.active_component(),
        };
        let kind = entry.kind();
        let at = self.marker.min(self.entries.len());
        self.entries.insert(at, entry);
        self.marker = at + 1;
        self.edited.insert(Node::Entry(index));
        self.sync_component_marker();
        events.push(DesignEvent::EntryAdded {
            entry: self.entry_key(index),
            kind,
        });
        Ok(index)
    }

    pub(crate) fn apply_add_feature(
        &mut self,
        class: usize,
        roles: &[String],
        expressions: &[String],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let class = feature_class_from_index(class)
            .ok_or_else(|| DesignError::internal("unknown feature class"))?;
        let static_roles: Vec<&'static str> = roles.iter().map(|r| intern(r)).collect();
        if !self.parametric() {
            // A direct feature keeps its sizes as plain numbers: it creates no parameter
            // objects, so it consumes no parameter numbers.
            let fid = self.component.add_feature_with_roles(class, &[]);
            self.direct_features.push(fid);
            if BODY_CLASSES.contains(&class) {
                let source = self.alloc();
                self.direct_bodies.push(DirectBody {
                    source,
                    ordinal: 0,
                    component: self.active_component(),
                    extent: None,
                });
            }
            return Ok(());
        }
        // The feature layer inserts the node at its marker, which sits before the first
        // feature the design marker rolls back: the same place the design inserts it.
        self.sync_component_marker();
        let fid = self.component.add_feature_with_roles(class, &static_roles);
        let entry = self.insert_at_marker(EntryData::Feature { fid, class }, events)?;
        let pids = self
            .component
            .feature(fid)
            .map(|f| f.parameters().to_vec())
            .unwrap_or_default();
        for (k, pid) in pids.into_iter().enumerate() {
            self.attach_parameter(
                entry,
                pid,
                expressions.get(k).map_or("0", String::as_str),
                events,
            )?;
        }
        self.write_through();
        Ok(())
    }

    fn attach_parameter(
        &mut self,
        entry: u64,
        pid: cw_features::ParamId,
        expression: &str,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let context = self.units.context();
        let (name, role) = match self.component.param(pid) {
            Some(p) => (p.name().to_owned(), p.role()),
            None => return Err(DesignError::internal("unknown model parameter")),
        };
        let number = name_number(&name);
        self.param_counter = self.param_counter.max(number);
        let unit = role_display_unit(role, &context);
        let index = self.alloc();
        self.params
            .add_model(
                index,
                number,
                &name,
                expression,
                &unit,
                entry,
                role,
                Some(pid),
            )
            .map_err(|e| request_error(&e))?;
        self.edited.insert(Node::Param(index));
        events.push(DesignEvent::ParameterAdded {
            parameter: self.param_key(index),
            name,
        });
        Ok(())
    }

    /// Stores a feature's geometric inputs and the entries they consume.
    fn attach_geometry(
        &mut self,
        index: u64,
        geometry: &crate::geometry::FeatureGeometry,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if matches!(geometry, crate::geometry::FeatureGeometry::ImportedBody(_)) {
            self.held_bodies.insert(index, 1);
        }
        if let crate::geometry::FeatureGeometry::PlaneSplit {
            plane: crate::construction::entity::Target::User(id),
            ..
        } = geometry
            && self.entry(*id).is_some()
        {
            self.record_dependency(*id, index, crate::recompute::DEP_INPUT, events)?;
        }
        for sketch in geometry.section_sketches() {
            self.record_dependency(sketch, index, crate::recompute::DEP_INPUT, events)?;
        }
        self.feature_geometry.insert(index, geometry.clone());
        self.given_bodies.remove(&index);
        self.ungiven.insert(index);
        self.note_profiles(index);
        Ok(())
    }

    fn revise_feature_parameters(
        &mut self,
        entry: u64,
        expected: FeatureClass,
        dimensions: &[(String, String)],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let Some(EntryData::Feature { fid, class }) = self.entry(entry).map(|e| &e.data) else {
            return Err(DesignError::bad_call("missing feature"));
        };
        if *class != expected {
            return Err(DesignError::bad_call("wrong feature class"));
        }
        let fid = *fid;
        // Several parameters may share a role (one size for each edge set).
        let mut prior = std::collections::BTreeMap::<String, std::collections::VecDeque<_>>::new();
        for index in self.params.owned_by(entry) {
            if let Some(ParamOwner::Model {
                role,
                registry: Some(pid),
                ..
            }) = self.params.record(index).map(|p| &p.owner)
            {
                prior
                    .entry(role.clone())
                    .or_default()
                    .push_back((index, *pid));
            }
        }
        let mut edits = Vec::new();
        let mut next = Vec::with_capacity(dimensions.len());
        for (role, expression) in dimensions {
            if let Some((index, pid)) = prior.get_mut(role).and_then(|p| p.pop_front()) {
                next.push(pid);
                edits.push((
                    index,
                    crate::journal::ParamEdit::Expression(expression.clone()),
                ));
            } else {
                let pid = self.component.allocate_param(intern(role), "0");
                self.attach_parameter(entry, pid, expression, events)?;
                next.push(pid);
            }
        }
        self.params.modify(&edits).map_err(|e| request_error(&e))?;
        for (index, _) in edits {
            self.edited.insert(Node::Param(index));
            events.push(DesignEvent::ParameterChanged {
                parameter: self.param_key(index),
            });
        }
        for index in self
            .params
            .release(prior.into_values().flatten().map(|(i, _)| i).collect())
        {
            events.push(DesignEvent::ParameterDeleted {
                name: format!("#{index}"),
            });
        }
        self.component
            .rebind_feature_parameters(fid, next)
            .map_err(|e| DesignError::internal(e.message()))?;
        self.edited.insert(Node::Entry(entry));
        self.write_through();
        Ok(())
    }

    pub(crate) fn apply_sketch_dimension(
        &mut self,
        sketch: u64,
        kind: SketchDimensionKind,
        expression: &str,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if !matches!(
            self.entry(sketch).map(|e| &e.data),
            Some(EntryData::Sketch { .. })
        ) {
            return Err(DesignError::internal("dimension on a non-sketch entry"));
        }
        // The role counts the sketch's dimensions of the same kind, the new one included,
        // on top of a start of 1: the first linear dimension is `Linear Dimension-2`.
        let same_kind = self
            .params
            .owned_by(sketch)
            .into_iter()
            .filter(|i| {
                matches!(
                    self.params.record(*i).map(|r| &r.owner),
                    Some(ParamOwner::Model { role, .. })
                        if SketchDimensionKind::of_role(role) == Some(kind)
                )
            })
            .count();
        let role_text = format!("{}-{}", kind.kind_name(), same_kind + 2);
        let role = intern(&role_text);
        let pid = self.component.allocate_param(role, "0");
        let name = self
            .component
            .param(pid)
            .map(|p| p.name().to_owned())
            .unwrap_or_default();
        let number = name_number(&name);
        self.param_counter = self.param_counter.max(number);
        let unit = role_display_unit(role, &self.units.context());
        let index = self.alloc();
        if let Err(e) = self.params.add_model(
            index,
            number,
            &name,
            expression,
            &unit,
            sketch,
            role,
            Some(pid),
        ) {
            self.component.remove_param(pid);
            return Err(request_error(&e));
        }
        self.edited.insert(Node::Param(index));
        self.edited.insert(Node::Entry(sketch));
        self.write_through();
        events.push(DesignEvent::ParameterAdded {
            parameter: self.param_key(index),
            name,
        });
        Ok(())
    }

    fn apply_design_type(
        &mut self,
        target: DesignType,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if target == self.design_type {
            return Ok(());
        }
        match target {
            DesignType::Direct => {
                // The timeline and all history are deleted; the bodies the history
                // produced stay as direct bodies, occurrences keep their current
                // placement.
                let (records, changed) = self.body_replay(self.marker, |_| true);
                self.freeze_solids(&records, &changed);
                self.derived_bodies.clear();
                self.derived_solids.clear();
                self.baked_bodies = u32::try_from(records.len()).unwrap_or(u32::MAX);
                for b in records {
                    self.direct_bodies.push(DirectBody {
                        source: b.source,
                        ordinal: b.ordinal,
                        component: b.component,
                        extent: b.extent,
                    });
                }
                let rolled_back: Vec<u64> = self
                    .occurrences
                    .keys()
                    .copied()
                    .filter(|i| !self.occurrence_live(*i))
                    .collect();
                for i in rolled_back {
                    self.occurrences.remove(&i);
                }
                let placements: Vec<(u64, Transform)> = self
                    .occurrences
                    .keys()
                    .filter_map(|i| self.computed_transform(*i).map(|t| (*i, t)))
                    .collect();
                let grounded: Vec<(u64, bool)> = self
                    .occurrences
                    .keys()
                    .map(|i| (*i, self.is_grounded(*i)))
                    .collect();
                let overrides: BTreeMap<Vec<u64>, Transform> = self
                    .path_overrides
                    .keys()
                    .chain(self.pending_paths.keys())
                    .chain(self.entries.iter().flat_map(|e| match &e.data {
                        EntryData::Snapshot { paths, .. } => {
                            paths.iter().map(|(p, _)| p).collect::<Vec<_>>()
                        }
                        _ => Vec::new(),
                    }))
                    .filter_map(|p| self.path_override(p).map(|t| (p.clone(), t)))
                    .collect();
                self.path_overrides = overrides;
                self.pending_paths.clear();
                for (i, g) in grounded {
                    if let Some(o) = self.occurrences.get_mut(&i) {
                        o.grounded = g;
                        o.moved_by = None;
                    }
                }
                for (i, t) in placements {
                    if let Some(o) = self.occurrences.get_mut(&i) {
                        o.base = o.pending.take().unwrap_or(t);
                        o.entry = None;
                    }
                }
                let entries: Vec<u64> = self.entries.iter().map(|e| e.index).collect();
                for e in entries {
                    let deleted = self.params.release_owner(e);
                    for d in deleted {
                        events.push(DesignEvent::ParameterDeleted {
                            name: format!("#{d}"),
                        });
                    }
                }
                self.entries.clear();
                self.marker = 0;
                self.deps.clear();
                self.results.clear();
                self.held_bodies.clear();
                self.held_owners.clear();
                self.lost_references.clear();
                self.edited.clear();
                self.component = Component::new_direct();
                self.catch_up_counter();
            }
            DesignType::Parametric => {
                let populated = self.baked_bodies > 0 || !self.direct_features.is_empty();
                let held = self.baked_bodies
                    + u32::try_from(
                        self.direct_features
                            .iter()
                            .filter(|f| {
                                self.component
                                    .feature(**f)
                                    .is_some_and(|f| BODY_CLASSES.contains(&f.class()))
                            })
                            .count(),
                    )
                    .unwrap_or(u32::MAX);
                self.direct_features.clear();
                self.component = Component::new();
                self.catch_up_counter();
                self.design_type = DesignType::Parametric;
                self.entries.clear();
                self.marker = 0;
                if populated {
                    // A populated direct design starts its history with one base feature
                    // holding the existing bodies.
                    let fid = self.component.add_feature(FeatureClass::BaseFeature);
                    let entry = self.insert_at_marker(
                        EntryData::Feature {
                            fid,
                            class: FeatureClass::BaseFeature,
                        },
                        events,
                    )?;
                    self.held_bodies.insert(entry, held);
                    // The base feature holds the direct bodies in their order; each
                    // keeps its owner, size and light bulb.
                    let old = std::mem::take(&mut self.direct_bodies);
                    let mut bulbs = BTreeMap::new();
                    for (k, b) in old.iter().enumerate() {
                        let k = u32::try_from(k).unwrap_or(u32::MAX);
                        if let Some(on) = self.body_bulbs.get(&(b.source, b.ordinal)) {
                            bulbs.insert((entry, k), *on);
                        }
                    }
                    let mut frozen = BTreeMap::new();
                    let mut forms = BTreeMap::new();
                    let mut moved = Vec::with_capacity(old.len());
                    for (ordinal, body) in old.iter().enumerate() {
                        let slot = u32::try_from(ordinal)
                            .map_err(|_| DesignError::bad_call("too many direct bodies"))?;
                        let key = (body.source, body.ordinal);
                        moved.push((key, (entry, slot)));
                        if let Some(shape) = self.frozen.remove(&key) {
                            frozen.insert((entry, slot), shape);
                        }
                        if let Some(net) = self.frozen_forms.remove(&key) {
                            forms.insert((entry, slot), net);
                        }
                    }
                    self.frozen = frozen;
                    self.frozen_forms = forms;
                    self.assets.rekey_bodies(&moved);
                    self.body_bulbs = bulbs;
                    self.held_owners
                        .insert(entry, old.iter().map(|b| (b.component, b.extent)).collect());
                    self.baked_bodies = 0;
                }
            }
        }
        self.design_type = target;
        // The bake evaluated geometry before replacing the old body layers.
        self.revision = next_revision();
        events.push(DesignEvent::DesignTypeChanged(target));
        Ok(())
    }

    fn apply_rename(
        &mut self,
        index: u64,
        name: &str,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let entry = self
            .entry(index)
            .ok_or_else(|| DesignError::internal("rename of an unknown entry"))?
            .clone();
        match entry.data {
            EntryData::Feature { fid, .. } => {
                self.component.rename(fid, name).map_err(|e| {
                    DesignError::new(
                        crate::error::ErrorCode::from_value(e.code() as i32),
                        e.message(),
                    )
                })?;
            }
            EntryData::Occurrence { occurrence } => {
                // The timeline name of an occurrence entry is the occurrence's name; the
                // component name is the part before the instance counter.
                let component_name = name.rsplit_once(':').map_or(name, |(c, _)| c);
                if let Some(c) = self.occurrences.get(&occurrence).map(|o| o.component) {
                    self.rename_component(c, component_name);
                }
            }
            EntryData::MovedOccurrence { .. } | EntryData::Ground { .. } => {
                if let Some(
                    EntryData::MovedOccurrence { name: n, .. } | EntryData::Ground { name: n, .. },
                ) = self.entry_mut(index).map(|e| &mut e.data)
                {
                    *n = name.to_owned();
                }
            }
            EntryData::Ucs => {
                if let Some(r) = self.construction.ucs.records.get_mut(&index) {
                    r.name = name.to_owned();
                }
            }
            EntryData::Construction { .. } => {
                if let Some(r) = self.construction.records.get_mut(&index) {
                    r.name = name.to_owned();
                }
            }
            EntryData::Assembly { .. } => self.assemblies.rename(index, name),
            _ => {
                if let Some(e) = self.entry_mut(index) {
                    match &mut e.data {
                        EntryData::Sketch { name: n, .. }
                        | EntryData::Snapshot { name: n, .. }
                        | EntryData::Group { name: n, .. } => *n = name.to_owned(),
                        _ => {}
                    }
                }
            }
        }
        let new_name = self
            .entry(index)
            .map(|e| self.entry_name(e))
            .unwrap_or_default();
        events.push(DesignEvent::EntryRenamed {
            entry: self.entry_key(index),
            name: new_name,
        });
        Ok(())
    }

    fn apply_add_group(
        &mut self,
        members: &[u64],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let first = members
            .iter()
            .filter_map(|m| self.pos(*m))
            .min()
            .ok_or_else(|| DesignError::internal("group without members"))?;
        let index = self.alloc();
        self.names.group += 1;
        let name = format!("Group{}", self.names.group);
        self.entries.insert(
            first,
            Entry {
                index,
                data: EntryData::Group {
                    name,
                    members: members.to_vec(),
                    collapsed: true,
                },
                suppressed: false,
                parent_group: None,
                component: ROOT,
            },
        );
        if first < self.marker {
            self.marker += 1;
        }
        // A member already shown through another group keeps that group.
        for e in &mut self.entries {
            if members.contains(&e.index) && e.parent_group.is_none() {
                e.parent_group = Some(index);
            }
        }
        events.push(DesignEvent::EntryAdded {
            entry: self.entry_key(index),
            kind: EntryKind::Group,
        });
        Ok(())
    }

    fn apply_reorder(
        &mut self,
        index: u64,
        before: Option<usize>,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let moving = self.span_positions(index);
        if moving.is_empty() {
            return Err(DesignError::internal("reorder of an unknown entry"));
        }
        let moving_set: HashSet<usize> = moving.iter().copied().collect();
        // Anchors: the node the moved nodes go before, and the node the marker sits
        // before (the first unmoved node at or after the marker).
        let target_index = match before {
            Some(b) if b < self.entries.len() => {
                if moving_set.contains(&b) {
                    return Ok(());
                }
                Some(self.entries[b].index)
            }
            _ => None,
        };
        let marker_anchor = (self.marker..self.entries.len())
            .find(|p| !moving_set.contains(p))
            .map(|p| self.entries[p].index);
        let mut moved = Vec::with_capacity(moving.len());
        let mut rest = Vec::with_capacity(self.entries.len());
        for (pos, e) in std::mem::take(&mut self.entries).into_iter().enumerate() {
            if moving_set.contains(&pos) {
                moved.push(e);
            } else {
                rest.push(e);
            }
        }
        let at = target_index
            .and_then(|t| rest.iter().position(|e| e.index == t))
            .unwrap_or(rest.len());
        let tail = rest.split_off(at);
        rest.extend(moved);
        rest.extend(tail);
        self.entries = rest;
        self.marker = marker_anchor
            .and_then(|a| self.pos(a))
            .unwrap_or(self.entries.len());
        // A reorder never takes an entry out of its group: the group's list follows the
        // new timeline order. An entry outside any group whose new neighbours both belong
        // to the same group joins that group.
        self.join_group_between_neighbours(index);
        self.sort_group_members(index);
        self.sync_component_order();
        self.sync_component_marker();
        self.edited.insert(Node::Entry(index));
        events.push(DesignEvent::EntryReordered {
            entry: self.entry_key(index),
        });
        Ok(())
    }

    /// The flattened positions an entry occupies as one timeline item: a collapsed
    /// group's node and its shown members, otherwise the entry's own node.
    pub fn span_positions(&self, index: u64) -> Vec<usize> {
        let Some(pos) = self.pos(index) else {
            return Vec::new();
        };
        match &self.entries[pos].data {
            EntryData::Group {
                collapsed: true, ..
            } => {
                let mut v: Vec<usize> = self
                    .entries
                    .iter()
                    .enumerate()
                    .filter(|(_, e)| e.parent_group == Some(index))
                    .map(|(p, _)| p)
                    .collect();
                v.push(pos);
                v.sort_unstable();
                v
            }
            _ => vec![pos],
        }
    }

    /// Puts an entry that belongs to no group into the group of both its neighbours, when
    /// they share one; it is listed right after its previous neighbour.
    fn join_group_between_neighbours(&mut self, index: u64) {
        let Some(pos) = self.pos(index) else {
            return;
        };
        if self.entries[pos].parent_group.is_some() || self.entries[pos].is_group() {
            return;
        }
        let (Some(prev), Some(next)) = (
            pos.checked_sub(1).and_then(|p| self.entries.get(p)),
            self.entries.get(pos + 1),
        ) else {
            return;
        };
        let (Some(group), prev_index) = (prev.parent_group, prev.index) else {
            return;
        };
        if next.parent_group != Some(group) {
            return;
        }
        if let Some(EntryData::Group { members, .. }) = self.entry_mut(group).map(|e| &mut e.data) {
            let at = members
                .iter()
                .position(|m| *m == prev_index)
                .map_or(members.len(), |p| p + 1);
            members.insert(at, index);
        }
        if let Some(e) = self.entry_mut(index) {
            e.parent_group = Some(group);
        }
    }

    /// Re-sorts the member list of the group an entry belongs to into timeline order.
    fn sort_group_members(&mut self, index: u64) {
        let Some(group) = self.entry(index).and_then(|e| e.parent_group) else {
            return;
        };
        let positions: HashMap<u64, usize> = self
            .entries
            .iter()
            .enumerate()
            .map(|(p, e)| (e.index, p))
            .collect();
        if let Some(EntryData::Group { members, .. }) = self.entry_mut(group).map(|e| &mut e.data) {
            members.sort_by_key(|m| positions.get(m).copied().unwrap_or(usize::MAX));
        }
    }

    /// Deletes one entry with its feature, owned parameters and dependencies.
    pub(crate) fn delete_entry(
        &mut self,
        index: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let pos = self
            .pos(index)
            .ok_or_else(|| DesignError::internal("delete of an unknown entry"))?;
        let entry = self.entries.remove(pos);
        self.given_bodies.remove(&index);
        self.ungiven.remove(&index);
        if pos < self.marker {
            self.marker -= 1;
        }
        match &entry.data {
            EntryData::Feature { fid, .. } => {
                self.component
                    .delete_me(*fid)
                    .map_err(|e| DesignError::internal(e.message()))?;
            }
            EntryData::Occurrence { occurrence } => {
                self.remove_occurrence(*occurrence, events)?;
            }
            EntryData::MovedOccurrence {
                occurrence,
                replaces,
                ..
            } => {
                // Deleting the move removes the new occurrence and brings the moved one
                // back.
                self.remove_occurrence(*occurrence, events)?;
                if let Some(o) = self.occurrences.get_mut(replaces) {
                    o.moved_by = None;
                }
            }
            EntryData::Ground { .. } => {}
            EntryData::Group { .. } => {
                for e in &mut self.entries {
                    if e.parent_group == Some(index) {
                        e.parent_group = None;
                    }
                }
            }
            EntryData::Sketch { .. } | EntryData::Snapshot { .. } => {}
            EntryData::Construction { .. } => self.forget_construction(index),
            EntryData::Ucs => self.forget_ucs(index),
            EntryData::Assembly { .. } => self.assemblies.forget(index),
        }
        // Parameters owned by the entry go with it, unless something still references
        // them; the feature layer's mirrors of non-feature owners go too.
        let owned_registry: Vec<(u64, Option<cw_features::ParamId>)> = self
            .params
            .owned_by(index)
            .into_iter()
            .map(|i| {
                let reg = match self.params.record(i).map(|r| &r.owner) {
                    Some(ParamOwner::Model { registry, .. }) => *registry,
                    _ => None,
                };
                (i, reg)
            })
            .collect();
        let deleted = self.params.release_owner(index);
        for (i, reg) in owned_registry {
            if deleted.contains(&i) {
                self.edited.remove(&Node::Param(i));
                if !matches!(entry.data, EntryData::Feature { .. })
                    && let Some(pid) = reg
                {
                    self.component.remove_param(pid);
                }
                events.push(DesignEvent::ParameterDeleted {
                    name: format!("#{i}"),
                });
            }
        }
        for e in &mut self.entries {
            if let EntryData::Group { members, .. } = &mut e.data {
                members.retain(|m| *m != index);
            }
        }
        // The consumers stay; each loses the reference it took from the deleted entry and
        // recomputes into error health.
        let lost: Vec<(u64, &'static str)> = self
            .deps
            .iter()
            .filter(|d| d.supplier == index && d.consumer != index)
            .map(|d| (d.consumer, lost_reference_identifier(&entry.data, d.bits)))
            .collect();
        for (c, identifier) in lost {
            let list = self.lost_references.entry(c).or_default();
            if !list.contains(&identifier) {
                list.push(identifier);
            }
            self.edited.insert(Node::Entry(c));
        }
        self.lost_references.remove(&index);
        self.sketches.taken.remove(&index);
        self.deps
            .retain(|d| d.supplier != index && d.consumer != index);
        self.results.remove(&index);
        self.held_bodies.remove(&index);
        if self.held_owners.remove(&index).is_some() {
            self.frozen.retain(|(id, _), _| *id != index);
            self.frozen_forms.retain(|(id, _), _| *id != index);
        }
        self.edited.remove(&Node::Entry(index));
        events.push(DesignEvent::EntryDeleted {
            entry: self.entry_key(index),
        });
        Ok(())
    }

    // ------------------------------------------------------------------ component sync

    /// Places the root component's marker before the first feature the design marker
    /// rolls back (none: no roll-back in the feature layer).
    pub fn sync_component_marker(&mut self) {
        if !self.parametric() {
            return;
        }
        let features_before = self.entries[..self.marker.min(self.entries.len())]
            .iter()
            .filter(|e| matches!(e.data, EntryData::Feature { .. }))
            .count();
        let total = self
            .entries
            .iter()
            .filter(|e| matches!(e.data, EntryData::Feature { .. }))
            .count();
        self.component
            .set_timeline_marker((features_before < total).then_some(features_before));
    }

    /// Reorders the root component's feature nodes to the timeline order of the feature
    /// entries.
    fn sync_component_order(&mut self) {
        let desired: Vec<FeatureId> = self
            .entries
            .iter()
            .filter_map(|e| match e.data {
                EntryData::Feature { fid, .. } => Some(fid),
                _ => None,
            })
            .collect();
        for (slot, want) in desired.iter().enumerate() {
            let current = desired.iter().copied().find(|f| {
                self.component
                    .feature(*f)
                    .and_then(cw_features::Feature::timeline_object)
                    == Some(slot)
            });
            if let Some(cur) = current
                && cur != *want
            {
                self.component.swap_timeline_slots(cur, *want);
            }
        }
    }

    /// The feature-layer timeline slot of every feature entry, in design order (for the
    /// consistency checks).
    #[cfg(test)]
    pub fn component_slots(&self) -> Vec<Option<usize>> {
        self.entries
            .iter()
            .filter_map(|e| match e.data {
                EntryData::Feature { fid, .. } => Some(
                    self.component
                        .feature(fid)
                        .and_then(cw_features::Feature::timeline_object),
                ),
                _ => None,
            })
            .collect()
    }

    /// Whether a light bulb target exists.
    pub fn bulb(&self, target: BulbTarget) -> Option<bool> {
        match target {
            BulbTarget::Sketch(i) => match self.entry(i).map(|e| &e.data) {
                Some(EntryData::Sketch { light_bulb, .. }) => Some(*light_bulb),
                _ => None,
            },
            BulbTarget::Occurrence(i) => self.occurrences.get(&i).map(|o| o.light_bulb),
            BulbTarget::Body(source, ordinal) => self
                .bodies()
                .iter()
                .any(|b| b.source == source && b.ordinal == ordinal)
                .then(|| self.body_bulb(source, ordinal)),
            BulbTarget::Group(g) => self.browser_groups.get(&g).map(|g| g.light_bulb),
            BulbTarget::Construction(i) => self
                .construction
                .records
                .get(&i)
                .filter(|_| self.construction_live(i))
                .map(|r| r.light_bulb),
            BulbTarget::FlatPatternLines(c, extent) => self.assets.patterns.get(&c).map(|p| {
                if extent {
                    !p.extent_lines_hidden
                } else {
                    !p.centre_lines_hidden
                }
            }),
        }
    }

    /// The parameter roles and values of an entry's model parameters.
    pub fn entry_parameters(&self, entry: u64) -> Vec<(String, f64)> {
        self.params
            .owned_by(entry)
            .into_iter()
            .filter_map(|i| {
                let role = match &self.params.record(i)?.owner {
                    ParamOwner::Model { role, .. } => role.clone(),
                    ParamOwner::User => return None,
                };
                Some((role, self.params.value(i).unwrap_or(f64::NAN)))
            })
            .collect()
    }
}

/// Applies the seed's units over the out-of-box units.
fn rebuild_units(mut units: DesignUnits, seed: &Seed) -> DesignUnits {
    if let Some(system) = UnitSystem::from_api(seed.unit_system) {
        units.activate(system);
    }
    if UnitSystem::from_api(seed.unit_system) == Some(UnitSystem::Custom) {
        if let Some(d) = DistanceUnits::from_api(seed.distance_units) {
            units.set_distance(d);
        }
        if let Some(m) = MassUnits::from_api(seed.mass_units) {
            units.set_mass(m);
        }
    }
    units
}

/// The next process-wide state revision.
fn next_revision() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seed() -> Seed {
        Seed {
            design_type: DesignType::Parametric,
            intent: DesignIntent::Hybrid,
            has_experience: true,
            unit_system: UnitSystem::MillimeterGram.api_value(),
            distance_units: 0,
            mass_units: 0,
        }
    }

    fn add_feature(s: &mut State, class: FeatureClass, exprs: &[&str]) -> u64 {
        let roles: Vec<String> = class
            .initial_parameter_roles()
            .iter()
            .map(|r| (*r).to_owned())
            .collect();
        s.apply(&Op::AddFeature {
            class: class.index(),
            roles,
            expressions: exprs.iter().map(|e| (*e).to_owned()).collect(),
        })
        .unwrap();
        s.entries[s.marker - 1].index
    }

    #[test]
    fn features_land_at_the_marker_and_the_component_follows() {
        let mut s = State::new(1, &seed());
        let a = add_feature(&mut s, FeatureClass::Extrude, &["10", "0"]);
        let b = add_feature(&mut s, FeatureClass::Extrude, &["20", "0"]);
        assert_eq!(s.marker, 2);
        // Roll back before b and insert c: c lands between a and b and is live.
        s.apply(&Op::SetMarker(1)).unwrap();
        let c = add_feature(&mut s, FeatureClass::Hole, &[]);
        let order: Vec<u64> = s.entries.iter().map(|e| e.index).collect();
        let (_, _) = (a, b);
        assert_eq!(order[1], c);
        assert_eq!(s.marker, 2);
        assert!(!s.is_rolled_back(c));
        assert!(s.is_rolled_back(order[2]));
        // The feature layer's nodes follow the design order.
        assert_eq!(s.component_slots(), vec![Some(0), Some(1), Some(2)]);
        // Parameter names come from the root component's counter.
        let names: Vec<String> = s
            .params
            .indices()
            .map(|i| s.params.param(i).unwrap().name().to_owned())
            .collect();
        assert_eq!(names, ["d1", "d2", "d3", "d4", "d5", "d6", "d7"]);
    }

    #[test]
    fn a_user_parameter_consumes_a_number() {
        let mut s = State::new(1, &seed());
        s.apply(&Op::AddUserParameter {
            name: "width".into(),
            source: crate::journal::UserParamSource::Expression("5".into()),
            unit: "mm".into(),
            comment: String::new(),
        })
        .unwrap();
        add_feature(&mut s, FeatureClass::Extrude, &["width * 2", "0"]);
        let names: Vec<String> = s
            .params
            .indices()
            .map(|i| s.params.param(i).unwrap().name().to_owned())
            .collect();
        assert_eq!(names, ["width", "d2", "d3"]);
        // The feature layer's registry mirrors the settled internal value.
        let fid = match s.entries[0].data {
            EntryData::Feature { fid, .. } => fid,
            _ => unreachable!(),
        };
        let pid = s.component.feature(fid).unwrap().parameters()[0];
        assert_eq!(s.component.param(pid).unwrap().expression(), "1 cm");
    }

    #[test]
    fn reorder_moves_a_collapsed_group_with_its_members() {
        let mut s = State::new(1, &seed());
        let ids: Vec<u64> = (0..4)
            .map(|_| add_feature(&mut s, FeatureClass::Box, &[]))
            .collect();
        s.apply(&Op::AddGroup(vec![ids[1], ids[2]])).unwrap();
        let group = s.entries[1].index;
        assert!(s.entries[1].is_group());
        s.apply(&Op::Reorder {
            entry: group,
            before: None,
        })
        .unwrap();
        let order: Vec<u64> = s.entries.iter().map(|e| e.index).collect();
        assert_eq!(order, vec![ids[0], ids[3], group, ids[1], ids[2]]);
        assert_eq!(s.marker, 5);
        assert_eq!(
            s.component_slots(),
            vec![Some(0), Some(1), Some(2), Some(3)]
        );
    }

    #[test]
    fn type_switch_round_trip_keeps_one_base_feature_and_the_counter() {
        let mut s = State::new(1, &seed());
        add_feature(&mut s, FeatureClass::Box, &[]);
        s.results.insert(
            s.entries[0].index,
            EntryResult {
                bodies: 1,
                ..EntryResult::default()
            },
        );
        s.apply(&Op::SetDesignType(DesignType::Direct)).unwrap();
        assert!(s.entries.is_empty());
        assert!(s.has_bodies());
        s.apply(&Op::SetDesignType(DesignType::Parametric)).unwrap();
        assert_eq!(s.entries.len(), 1);
        assert_eq!(
            s.entries[0].kind(),
            EntryKind::Feature(FeatureClass::BaseFeature)
        );
        // The counter did not restart: the box consumed d1..d5.
        s.apply(&Op::AddUserParameter {
            name: "p".into(),
            source: crate::journal::UserParamSource::Value(1.0),
            unit: "mm".into(),
            comment: String::new(),
        })
        .unwrap();
        let i = s.params.index_by_name("p").unwrap();
        assert!(s.params.record(i).unwrap().number > 5);
    }
}
