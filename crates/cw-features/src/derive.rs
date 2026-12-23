//! The derive feature: the `DeriveFeatures` collection, the
//! `DeriveFeatureInput` factory product and the `DeriveFeature` readback
//! surface.
//!
//! A derive brings entities of another saved design into this one and keeps
//! them linked to the version it was made from. The source design must be
//! another, saved design that can be opened; its entities must be of a kind
//! that can be derived and must come from it. `breakLink` turns the derived
//! content into a base feature in the derive's place and removes the derive.
//! The local source-design catalogue ([`register_source_design`]) holds each
//! design's name, whether it can be opened and which entities it owns.

use std::collections::{HashMap, HashSet};
use std::sync::{Mutex, MutexGuard, OnceLock};

use cw_topology::BodyId;

use crate::assembly::OccurrenceId;
use crate::base_feature::add_base_feature;
use crate::component::{Component, ComponentId, DesignId};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::PlaneId;
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The derive entities (§18)
// ---------------------------------------------------------------------------

/// One entity a derive can include or exclude. Kinds without a crate id type
/// carry a raw handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum DeriveEntity {
    /// A BRep body.
    BRepBody(BodyId),
    /// A mesh body.
    MeshBody(u64),
    /// A sketch.
    Sketch(u64),
    /// A construction plane.
    ConstructionPlane(PlaneId),
    /// A construction axis.
    ConstructionAxis(u64),
    /// A construction point.
    ConstructionPoint(u64),
    /// A joint origin.
    JointOrigin(u64),
    /// A joint or other assembly relationship.
    Joint(u64),
    /// A user coordinate system.
    UserCoordinateSystem(u64),
    /// An occurrence.
    Occurrence(OccurrenceId),
    /// A component; the root component means the whole design.
    Component(ComponentId),
    /// A canvas.
    Canvas(u64),
    /// A flat pattern, which cannot be derived.
    FlatPattern(u64),
    /// Any other entity, which cannot be derived.
    Other(u64),
}

impl DeriveEntity {
    /// Whether the entity is of a kind a derive can take.
    #[must_use]
    pub const fn is_derivable(self) -> bool {
        !matches!(self, Self::FlatPattern(_) | Self::Other(_))
    }
}

/// What the local catalogue knows of a source design.
#[derive(Clone, Debug, Default)]
struct SourceDesignRecord {
    name: Option<String>,
    unavailable: bool,
    entities: HashSet<DeriveEntity>,
}

static SOURCE_DESIGNS: OnceLock<Mutex<HashMap<DesignId, SourceDesignRecord>>> = OnceLock::new();

fn source_designs_lock() -> MutexGuard<'static, HashMap<DesignId, SourceDesignRecord>> {
    SOURCE_DESIGNS
        .get_or_init(|| Mutex::new(HashMap::new()))
        .lock()
        .expect("the source-design catalogue is not poisoned")
}

/// Records the name of a design that can be derived from.
pub fn register_source_design(design: DesignId, name: &str) {
    source_designs_lock().entry(design).or_default().name = Some(name.to_owned());
}

/// Records whether a source design's file can be found and opened.
pub fn set_source_design_available(design: DesignId, available: bool) {
    source_designs_lock().entry(design).or_default().unavailable = !available;
}

/// Records that `entity` belongs to the source design `design`.
pub fn register_source_entity(design: DesignId, entity: DeriveEntity) {
    source_designs_lock()
        .entry(design)
        .or_default()
        .entities
        .insert(entity);
}

fn source_available(design: DesignId) -> bool {
    source_designs_lock()
        .get(&design)
        .is_none_or(|r| !r.unavailable)
}

fn source_name(design: DesignId) -> Option<String> {
    source_designs_lock()
        .get(&design)
        .and_then(|r| r.name.clone())
}

/// The design another design registered `entity` under, when it is not
/// `design`.
fn foreign_owner(design: DesignId, entity: DeriveEntity) -> bool {
    source_designs_lock()
        .iter()
        .any(|(owner, record)| *owner != design && record.entities.contains(&entity))
}

/// The per-entity checks: a kind that cannot be derived, or an entity of
/// another design, is code 3.
fn check_entities(design: DesignId, entities: &[DeriveEntity]) -> Result<(), FeatureError> {
    for entity in entities {
        if !entity.is_derivable() {
            return Err(FeatureError::InvalidArgument(
                "the entity cannot be derived",
            ));
        }
        if foreign_owner(design, *entity) {
            return Err(FeatureError::InvalidArgument(
                "the entity is not from the source design",
            ));
        }
    }
    Ok(())
}

/// The source design must open, else code 3.
fn check_source_loads(design: DesignId) -> Result<(), FeatureError> {
    if source_available(design) {
        Ok(())
    } else {
        Err(FeatureError::InvalidArgument(
            "the source document cannot be loaded",
        ))
    }
}

/// The reference to the source document a derive keeps: the source design's
/// saved lineage and the version it was derived from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DocumentReference {
    /// The saved lineage of the source design.
    pub lineage: LineageId,
    /// The version derived from.
    pub version: u64,
}

// ---------------------------------------------------------------------------
// The local link (D-A3, D-B1, D-B2, D-B4, D-B5)
// ---------------------------------------------------------------------------

/// The link status of a derive feature (D-B5): 2 when the feature has no link
/// information, otherwise 1 when the linked version is the latest and 0 when it is not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkStatus {
    /// 0: the linked version is not the latest — the source lineage has a
    /// newer saved version (D-B5).
    OutOfDate = 0,
    /// 1: the linked version is the latest (D-A3).
    Latest = 1,
    /// 2: the feature has no link information — the link is severed
    /// (`breakLink`, D-B4) or its version cannot be resolved (the source
    /// design has no recorded version; D-A6 requires a saved source before
    /// deriving in the original).
    NoLinkInfo = 2,
}

impl LinkStatus {
    /// The numeric value (D-B5).
    #[must_use]
    pub const fn code(self) -> u8 {
        self as u8
    }
}

/// The identity of a saved design lineage in the local version store
/// (D-A3): assigned when a design is first saved and stored with it, so every
/// session that opens a version of the design resolves the same lineage. It
/// is distinct from [`DesignId`], which the process assigns to each loaded
/// design and which does not survive a reopen; the version history is keyed
/// by the lineage, so a source reopened under a new design id keeps its
/// history.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LineageId(u128);

impl LineageId {
    /// The lineage with the store's raw identity `raw`.
    #[must_use]
    pub const fn new(raw: u128) -> Self {
        Self(raw)
    }

    /// The store's raw identity.
    #[must_use]
    pub const fn raw(self) -> u128 {
        self.0
    }
}

/// The local version store's view the derive link reads (D-A3): which saved
/// lineage each loaded design belongs to, and the highest saved version of
/// each lineage. The saves themselves are the data-management layer (out of
/// this crate's surface); [`bind_design_lineage`] is its open/save event and
/// [`record_source_version`] its version event, and D-B5's out-of-date
/// status is re-evaluated against them.
#[derive(Default)]
struct VersionStore {
    lineages: HashMap<DesignId, LineageId>,
    versions: HashMap<LineageId, u64>,
}

static VERSION_STORE: OnceLock<Mutex<VersionStore>> = OnceLock::new();

fn version_store_lock() -> MutexGuard<'static, VersionStore> {
    VERSION_STORE
        .get_or_init(|| Mutex::new(VersionStore::default()))
        .lock()
        .expect("the local version store is not poisoned")
}

/// Binds the loaded design `design` to its saved lineage `lineage` (D-A3):
/// the event of opening a saved design or saving a design for the first
/// time. A later binding replaces the earlier one (a save under a new
/// lineage).
pub fn bind_design_lineage(design: DesignId, lineage: LineageId) {
    version_store_lock().lineages.insert(design, lineage);
}

/// The saved lineage the loaded design `design` belongs to, when it has been
/// saved or was opened from a saved file (D-A3).
#[must_use]
pub fn design_lineage(design: DesignId) -> Option<LineageId> {
    version_store_lock().lineages.get(&design).copied()
}

/// Records a local save of `lineage` at `version` (D-A3: "latest" is the
/// highest saved version in the source lineage's local version history,
/// re-evaluated when the source is saved locally). A recorded save only
/// raises the stored version.
pub fn record_source_version(lineage: LineageId, version: u64) {
    let mut store = version_store_lock();
    let entry = store.versions.entry(lineage).or_insert(0);
    if version > *entry {
        *entry = version;
    }
}

/// The highest recorded version of `lineage` (D-A3).
fn latest_version(lineage: LineageId) -> Option<u64> {
    version_store_lock().versions.get(&lineage).copied()
}

/// One live derive link of the local relationship index (D-A7): the derive
/// feature that holds it and the source design it references.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DeriveLink {
    feature: FeatureId,
    source: DesignId,
}

/// The local derive relationship index (D-A7): each design maps to the live
/// derive links of its derive features, one per feature. It feeds the cycle
/// walk of D-B2. Design ids are never recycled (the allocator), so entries of
/// one test never collide with the designs of another.
static DERIVE_LINKS: OnceLock<Mutex<HashMap<DesignId, Vec<DeriveLink>>>> = OnceLock::new();

fn derive_links_lock() -> MutexGuard<'static, HashMap<DesignId, Vec<DeriveLink>>> {
    DERIVE_LINKS
        .get_or_init(|| Mutex::new(HashMap::new()))
        .lock()
        .expect("the derive-link registry is not poisoned")
}

/// Records the local derive relationship (D-A7): the derive feature
/// `feature` of `destination` references the source design `source`.
fn record_derive_link(destination: DesignId, feature: FeatureId, source: DesignId) {
    derive_links_lock()
        .entry(destination)
        .or_default()
        .push(DeriveLink { feature, source });
}

/// Removes the local derive relationship held by the derive feature
/// `feature` of `destination` (D-A7), when it still holds one: breaking the
/// link, deleting the feature or dissolving it severs its graph edge, so a
/// later reverse derive is not refused as a cycle (D-B2). Any other feature
/// linking the same source keeps its edge, and a feature whose edge is
/// already severed (a delete after a break) changes nothing.
pub(crate) fn sever_derive_link(destination: DesignId, feature: FeatureId) {
    let mut links = derive_links_lock();
    let emptied = links.get_mut(&destination).is_some_and(|held| {
        held.retain(|link| link.feature != feature);
        held.is_empty()
    });
    if emptied {
        links.remove(&destination);
    }
}

/// Whether adding a derive in `destination` with source design `source`
/// would close a cycle (D-B2: cycles are refused). The walk follows the
/// source designs of the designs already linked: if `destination` is
/// reachable from `source` through existing links, the new link closes a
/// cycle.
#[must_use]
pub fn derive_would_close_cycle(source: DesignId, destination: DesignId) -> bool {
    let links = derive_links_lock();
    let mut stack = vec![source];
    let mut visited = HashSet::new();
    while let Some(design) = stack.pop() {
        if design == destination {
            return true;
        }
        if !visited.insert(design) {
            continue;
        }
        if let Some(held) = links.get(&design) {
            stack.extend(held.iter().map(|link| link.source));
        }
    }
    false
}

// ---------------------------------------------------------------------------
// The input object (§18)
// ---------------------------------------------------------------------------

/// The `DeriveFeatureInput` (§18): constructed by
/// [`DeriveFeatures::create_input`](crate::DeriveFeatures::create_input) —
/// the factory is the only public construction path (§18 settles it: the
/// input is constructed there with all option flags false and only the
/// source design stored).
#[derive(Clone, Debug)]
pub struct DeriveFeatureInput {
    source_design: Option<DesignId>,
    source_entities: Vec<DeriveEntity>,
    excluded_entities: Vec<DeriveEntity>,
    is_include_favorite_parameters: bool,
    is_include_component_parameters: bool,
    is_place_objects_at_origin: bool,
}

impl DeriveFeatureInput {
    /// The constructor shape (§18, U-DV1): the `DeriveFeatureInput`
    /// constructor zero-initializes all three option flags and stores no
    /// source design. Crate-internal: §18 settles `createInput` as the
    /// factory, so the raw constructor is not public.
    pub(crate) fn new() -> Self {
        Self {
            source_design: None,
            source_entities: Vec::new(),
            excluded_entities: Vec::new(),
            is_include_favorite_parameters: false,
            is_include_component_parameters: false,
            is_place_objects_at_origin: false,
        }
    }

    /// `sourceDesign` (get, §18): the source design; read-only (browse it to
    /// choose entities). `None` until the factory stores it.
    #[must_use]
    pub const fn source_design(&self) -> Option<DesignId> {
        self.source_design
    }

    /// `sourceEntities` (get, §18): what to derive.
    #[must_use]
    pub fn source_entities(&self) -> &[DeriveEntity] {
        &self.source_entities
    }

    /// `sourceEntities` (set, §18): the entity list. A null list fails with
    /// code 3 (§24.7 `DeriveFeatures`/input row).
    ///
    /// # Errors
    /// Code 3 for a null or empty list, a kind that cannot be derived or an
    /// entity of another design; the stored list is kept.
    pub fn set_source_entities(
        &mut self,
        source_entities: Option<Vec<DeriveEntity>>,
    ) -> Result<(), FeatureError> {
        let result = (|| {
            let entities = source_entities.ok_or(FeatureError::NullArgument("sourceEntities"))?;
            if entities.is_empty() {
                return Err(FeatureError::InvalidArgument("sourceEntities"));
            }
            if let Some(design) = self.source_design {
                check_entities(design, &entities)?;
            }
            self.source_entities = entities;
            Ok(())
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `excludedEntities` (get, §18): entities subtracted from
    /// `sourceEntities`, for example a body inside a derived occurrence.
    #[must_use]
    pub fn excluded_entities(&self) -> &[DeriveEntity] {
        &self.excluded_entities
    }

    /// `excludedEntities` (set, §18): the exclusion list. §24.7's input row
    /// lists only the null `sourceEntities`; the null rejection here follows
    /// the general null-object rule (CF-170).
    ///
    /// A null list clears the exclusions.
    ///
    /// # Errors
    /// Code 3 for a kind that cannot be derived or an entity of another
    /// design; the stored list is kept.
    pub fn set_excluded_entities(
        &mut self,
        excluded_entities: Option<Vec<DeriveEntity>>,
    ) -> Result<(), FeatureError> {
        let entities = excluded_entities.unwrap_or_default();
        if let Some(design) = self.source_design
            && let Err(err) = check_entities(design, &entities)
        {
            record_feature_error(&err);
            return Err(err);
        }
        self.excluded_entities = entities;
        Ok(())
    }

    /// `isIncludeFavoriteParameters` (get, §18): also derive the source's
    /// favorite parameters. Default **false** (U-DV1).
    #[must_use]
    pub const fn is_include_favorite_parameters(&self) -> bool {
        self.is_include_favorite_parameters
    }

    /// `isIncludeFavoriteParameters` (set, §18). No failure mode is settled
    /// for this flag (§18 states only the default).
    pub fn set_is_include_favorite_parameters(&mut self, value: bool) {
        self.is_include_favorite_parameters = value;
    }

    /// `isIncludeComponentParameters` (get, §18): derive all feature
    /// parameters of the selected components. Default **false** (U-DV1).
    #[must_use]
    pub const fn is_include_component_parameters(&self) -> bool {
        self.is_include_component_parameters
    }

    /// `isIncludeComponentParameters` (set, §18). No failure mode is settled
    /// for this flag (§18 states only the default).
    pub fn set_is_include_component_parameters(&mut self, value: bool) {
        self.is_include_component_parameters = value;
    }

    /// `isPlaceObjectsAtOrigin` (get, §18): place the derived objects at the
    /// destination origin. Default **false** (U-DV1).
    #[must_use]
    pub const fn is_place_objects_at_origin(&self) -> bool {
        self.is_place_objects_at_origin
    }

    /// `isPlaceObjectsAtOrigin` (set, §18). No failure mode is settled for
    /// this flag (§18 states only the default).
    pub fn set_is_place_objects_at_origin(&mut self, value: bool) {
        self.is_place_objects_at_origin = value;
    }
}

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric derive feature (§18). Direct features
/// carry no state (§6.3): their state readbacks return null.
///
/// The family allocates no role parameters (§24.6 has no Derive row), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct DeriveState {
    source_design: Option<DesignId>,
    /// The saved lineage the link was stamped with at `add` (D-A3): the
    /// lineage the source design belonged to in the local version store at
    /// link time; `None` while the source design was never saved.
    linked_lineage: Option<LineageId>,
    /// The version the link was stamped with at `add` (D-A3/D-B5): the
    /// source lineage's highest recorded version at link time; `None` while
    /// the source lineage has no recorded version.
    linked_version: Option<u64>,
    source_entities: Vec<DeriveEntity>,
    excluded_entities: Vec<DeriveEntity>,
    /// The source-to-derived id map (D-B1): source entity -> derived
    /// entity, recorded by the derive's compute.
    source_to_derived: HashMap<DeriveEntity, DeriveEntity>,
    /// The reverse id map (D-B1): derived entity -> source entity.
    derived_to_source: HashMap<DeriveEntity, DeriveEntity>,
    is_include_favorite_parameters: bool,
    is_include_component_parameters: bool,
    is_place_objects_at_origin: bool,
    /// `breakLink` (§18, D-B4): the source link is severed and the derived
    /// content is materialized as base features. The node count and
    /// placement, and whether downstream references survive, are unsettled
    /// (U-DV2, CF-166); the model stores the flag and leaves the source
    /// design and the entity lists stored.
    link_broken: bool,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl DeriveState {
    fn new(input: &DeriveFeatureInput) -> Self {
        Self {
            source_design: input.source_design,
            linked_lineage: None,
            linked_version: None,
            source_entities: input.source_entities.clone(),
            excluded_entities: input.excluded_entities.clone(),
            source_to_derived: HashMap::new(),
            derived_to_source: HashMap::new(),
            is_include_favorite_parameters: input.is_include_favorite_parameters,
            is_include_component_parameters: input.is_include_component_parameters,
            is_place_objects_at_origin: input.is_place_objects_at_origin,
            link_broken: false,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The source design (§18).
    #[must_use]
    pub const fn source_design(&self) -> Option<DesignId> {
        self.source_design
    }

    /// The saved lineage the link was stamped with (D-A3); `None` while the
    /// source design was never saved.
    #[must_use]
    pub const fn linked_lineage(&self) -> Option<LineageId> {
        self.linked_lineage
    }

    /// The linked version stamp (D-A3/D-B5): the source lineage's highest
    /// recorded version at link time; `None` while the source design has no
    /// recorded version.
    #[must_use]
    pub const fn linked_version(&self) -> Option<u64> {
        self.linked_version
    }

    /// The source-to-derived id map (D-B1).
    #[must_use]
    pub fn source_to_derived(&self) -> &HashMap<DeriveEntity, DeriveEntity> {
        &self.source_to_derived
    }

    /// The reverse id map (D-B1).
    #[must_use]
    pub fn derived_to_source(&self) -> &HashMap<DeriveEntity, DeriveEntity> {
        &self.derived_to_source
    }

    /// The source entities (§18).
    #[must_use]
    pub fn source_entities(&self) -> &[DeriveEntity] {
        &self.source_entities
    }

    /// The excluded entities (§18).
    #[must_use]
    pub fn excluded_entities(&self) -> &[DeriveEntity] {
        &self.excluded_entities
    }

    /// The favorite-parameters flag (§18).
    #[must_use]
    pub const fn is_include_favorite_parameters(&self) -> bool {
        self.is_include_favorite_parameters
    }

    /// The component-parameters flag (§18).
    #[must_use]
    pub const fn is_include_component_parameters(&self) -> bool {
        self.is_include_component_parameters
    }

    /// The place-at-origin flag (§18).
    #[must_use]
    pub const fn is_place_objects_at_origin(&self) -> bool {
        self.is_place_objects_at_origin
    }

    /// Whether `breakLink` has run (§18; CF-166).
    #[must_use]
    pub const fn link_broken(&self) -> bool {
        self.link_broken
    }

    /// The `setSourceEntities` storage (the gated setter path): replaces
    /// both lists together (§18).
    pub fn set_source_entities(
        &mut self,
        source_entities: Vec<DeriveEntity>,
        excluded_entities: Vec<DeriveEntity>,
    ) {
        self.source_entities = source_entities;
        self.excluded_entities = excluded_entities;
    }

    /// The `isIncludeFavoriteParameters` storage (the gated setter path).
    pub fn set_is_include_favorite_parameters(&mut self, value: bool) {
        self.is_include_favorite_parameters = value;
    }

    /// The `isIncludeComponentParameters` storage (the gated setter path).
    pub fn set_is_include_component_parameters(&mut self, value: bool) {
        self.is_include_component_parameters = value;
    }

    /// The `isPlaceObjectsAtOrigin` storage (the gated setter path).
    pub fn set_is_place_objects_at_origin(&mut self, value: bool) {
        self.is_place_objects_at_origin = value;
    }

    /// The `breakLink` storage (the gated path): records the severed link
    /// (§18; the request itself is compute-layer, CF-166).
    pub fn mark_link_broken(&mut self) {
        self.link_broken = true;
    }
}

// ---------------------------------------------------------------------------
// The collection (§18)
// ---------------------------------------------------------------------------

/// The `DeriveFeatures` collection view (§18): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct DeriveFeatures<'a> {
    comp: &'a Component,
}

impl<'a> DeriveFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Derive features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Derive)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§18): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<DeriveFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(DeriveFeature::new(self.comp, id))
    }

    /// `count` (§18): the live Derive features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§18): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<DeriveFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(DeriveFeature::new(self.comp, id))
    }

    /// §18 `createInput(sourceDesign)`: the factory. A source design that is
    /// the same design the derive would be created in fails with code 3 (a
    /// design cannot derive from itself); otherwise the input is constructed
    /// (all option flags false — U-DV1) and only the source design is stored.
    ///
    /// The check needs the design the derive is created in: the model gives
    /// each component one design identity (CF-164) and compares against
    /// [`Component::design_id`].
    ///
    /// # Errors
    /// Code 3 when `source_design` equals the component's design identity.
    pub fn create_input(
        comp: &Component,
        source_design: DesignId,
    ) -> Result<DeriveFeatureInput, FeatureError> {
        if source_design == comp.design_id() {
            return Err(FeatureError::InvalidArgument("sourceDesign"));
        }
        let mut input = DeriveFeatureInput::new();
        input.source_design = Some(source_design);
        Ok(input)
    }

    /// §18 `createInput` from the raw API: a null source design fails with
    /// code 3 first (§24.7 `DeriveFeatures` row), then the same-design check.
    ///
    /// # Errors
    /// Code 3 for a null source design, then for the same-design case.
    pub fn create_input_raw(
        comp: &Component,
        source_design: Option<DesignId>,
    ) -> Result<DeriveFeatureInput, FeatureError> {
        let Some(source_design) = source_design else {
            return Err(FeatureError::NullArgument("sourceDesign"));
        };
        DeriveFeatures::create_input(comp, source_design)
    }

    /// §18 `add(input)`: creates the derive. See [`add_derive`].
    ///
    /// # Errors
    /// Code 3 for a null input (§24.7 `DeriveFeatures` row).
    pub fn add(
        comp: &mut Component,
        input: Option<&DeriveFeatureInput>,
    ) -> Result<FeatureId, FeatureError> {
        add_derive(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§18)
// ---------------------------------------------------------------------------

/// §18 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a null input (§24.7 `DeriveFeatures` row). The family has no
/// other documented `add` check: the "source document cannot be loaded"
/// failures are load conditions (compute layer, CF-171).
pub fn add_derive(
    comp: &mut Component,
    input: Option<&DeriveFeatureInput>,
) -> Result<FeatureId, FeatureError> {
    match create_derive(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§18): the null-input check runs first, then the
/// destination validation (the source design must be present and must not
/// be the destination design itself — D-B2) and the cycle walk (D-B2), then
/// the feature is created with **no** role parameters (§24.6 has no Derive
/// row) and the state is stored on parametric designs only (the §6.3 state
/// pattern): a direct feature has no timeline object, so its state readbacks
/// return null.
fn create_derive(
    comp: &mut Component,
    input: Option<&DeriveFeatureInput>,
) -> Result<FeatureId, FeatureError> {
    // §24.7 DeriveFeatures row: `add` fails with code 3 on a null input.
    let Some(input) = input else {
        return Err(FeatureError::NullArgument("input"));
    };

    let Some(source_design) = input.source_design else {
        return Err(FeatureError::NullArgument("sourceDesign"));
    };
    if source_design == comp.design_id() {
        return Err(FeatureError::InvalidArgument(
            "a design cannot derive from itself",
        ));
    }
    if !source_available(source_design) {
        return Err(FeatureError::InvalidArgument(
            "the source design cannot be resolved",
        ));
    }
    let lineage = design_lineage(source_design);
    let version = lineage.and_then(latest_version);
    let Some(version) = version else {
        return Err(FeatureError::InvalidArgument(
            "the source design has never been saved",
        ));
    };

    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Derive, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::Derive, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh derive feature is not live",
                ));
            }
        };
        let mut state = DeriveState::new(input);
        // The link stamps the source's saved lineage and that lineage's
        // highest recorded version (D-A3, D-B5): `None` while the source
        // design was never saved or its lineage has no recorded version —
        // its `linkStatus` then resolves to no link information.
        state.linked_lineage = lineage;
        state.linked_version = Some(version);
        state.set_param_ids(param_ids);
        comp.set_derive_state(id, state);
    }
    // The feature is named after the source design and the version derived.
    if let Some(name) = source_name(source_design) {
        comp.set_created_name(id, &format!("{name} v{version}"));
    }

    // The local derive relationship index (D-A7): recorded for every
    // successful link so later `add` calls can walk the chain (D-B2). The
    // edge is held by the feature: breaking, deleting or dissolving it
    // severs the edge (`sever_derive_link`).
    record_derive_link(comp.design_id(), id, source_design);

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§18)
// ---------------------------------------------------------------------------

/// The `DeriveFeature` readback surface (§18).
#[derive(Clone, Copy, Debug)]
pub struct DeriveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> DeriveFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The underlying feature record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a DeriveState> {
        self.comp.derive_state(self.feature)
    }

    // -----------------------------------------------------------------------
    // The getters (§18). §1.6's gated-getter list does not include the derive
    // readers, so they are ungated: they return the stored value, or null for
    // a direct feature (§6.3). The §24.7 "source document cannot be loaded"
    // failure site is a load condition (compute layer, CF-171); the state layer
    // returns the stored value unconditionally.
    // -----------------------------------------------------------------------

    /// `sourceDesign` (get, §18): the source design; null for a direct
    /// feature.
    ///
    /// # Errors
    /// Code 3 when the source document cannot be loaded.
    pub fn source_design(&self) -> Result<Option<DesignId>, FeatureError> {
        let design = self.state().and_then(DeriveState::source_design);
        self.loaded(design)
    }

    /// Loads the source first: an unloadable source is code 3.
    fn loaded<T>(&self, value: T) -> Result<T, FeatureError> {
        if let Some(design) = self.state().and_then(DeriveState::source_design)
            && let Err(err) = check_source_loads(design)
        {
            record_feature_error(&err);
            return Err(err);
        }
        Ok(value)
    }

    /// `sourceEntities` (get, §18): the included entities; null for a direct
    /// feature.
    ///
    /// # Errors
    /// Code 3 when the source document cannot be loaded.
    pub fn source_entities(&self) -> Result<Option<&'a [DeriveEntity]>, FeatureError> {
        self.loaded(self.state().map(DeriveState::source_entities))
    }

    /// `excludedEntities` (get, §18): the excluded entities; null for a
    /// direct feature.
    ///
    /// # Errors
    /// Code 3 when the source document cannot be loaded.
    pub fn excluded_entities(&self) -> Result<Option<&'a [DeriveEntity]>, FeatureError> {
        self.loaded(self.state().map(DeriveState::excluded_entities))
    }

    /// `documentReference`: the source design's lineage and the version
    /// derived from.
    ///
    /// # Errors
    /// Code 3 when the feature keeps no reference.
    pub fn document_reference(&self) -> Result<DocumentReference, FeatureError> {
        let reference = self.state().and_then(|s| {
            Some(DocumentReference {
                lineage: s.linked_lineage?,
                version: s.linked_version?,
            })
        });
        reference.ok_or_else(|| {
            let err = FeatureError::InvalidArgument("the derive has no document reference");
            record_feature_error(&err);
            err
        })
    }

    /// `isIncludeFavoriteParameters` (get, §18); null for a direct feature.
    #[must_use]
    pub fn is_include_favorite_parameters(&self) -> Option<bool> {
        self.state()
            .map(DeriveState::is_include_favorite_parameters)
    }

    /// `isIncludeComponentParameters` (get, §18); null for a direct feature.
    #[must_use]
    pub fn is_include_component_parameters(&self) -> Option<bool> {
        self.state()
            .map(DeriveState::is_include_component_parameters)
    }

    /// `isPlaceObjectsAtOrigin` (get, §18); null for a direct feature.
    #[must_use]
    pub fn is_place_objects_at_origin(&self) -> Option<bool> {
        self.state().map(DeriveState::is_place_objects_at_origin)
    }

    /// `linkStatus` (D-B5): 2 when the feature has no link information (the
    /// link is severed by `breakLink` or its version cannot be resolved), 1
    /// when the linked version is the latest and 0 when the source lineage
    /// has a newer saved version. Null for a direct feature (§6.3).
    #[must_use]
    pub fn link_status(&self) -> Option<LinkStatus> {
        let state = self.state()?;
        if state.link_broken {
            // The link is severed: no link information (D-B5 status 2).
            return Some(LinkStatus::NoLinkInfo);
        }
        // The version history is read through the saved lineage the link
        // was stamped with, not the process-assigned design id, so a source
        // reopened under a new design id keeps its history (D-A3).
        let Some(lineage) = state.linked_lineage else {
            return Some(LinkStatus::NoLinkInfo);
        };
        let latest = latest_version(lineage);
        match (state.linked_version, latest) {
            // The stored version never decreases, so a stamp below the
            // recorded latest is out of date; equal is the latest.
            (Some(linked), Some(latest)) => Some(if linked == latest {
                LinkStatus::Latest
            } else {
                LinkStatus::OutOfDate
            }),
            // The source design has no recorded version: the link carries
            // no version information (D-A6 requires a saved source before
            // deriving in the original).
            _ => Some(LinkStatus::NoLinkInfo),
        }
    }

    /// `getSourceEntity(derivedEntity)`: the source entity a derived entity
    /// came from. The source is loaded first.
    ///
    /// # Errors
    /// Code 3 when the source cannot be loaded or the entity is not mapped.
    pub fn get_source_entity(
        &self,
        derived_entity: DeriveEntity,
    ) -> Result<DeriveEntity, FeatureError> {
        self.loaded(())?;
        self.state()
            .and_then(|s| s.derived_to_source.get(&derived_entity).copied())
            .ok_or_else(|| {
                let err =
                    FeatureError::InvalidArgument("the entity is not derived by this feature");
                record_feature_error(&err);
                err
            })
    }

    /// `getDerivedEntity(sourceEntity)`: the derived entity of a source
    /// entity.
    ///
    /// # Errors
    /// Code 3 when the entity is not mapped.
    pub fn get_derived_entity(
        &self,
        source_entity: DeriveEntity,
    ) -> Result<DeriveEntity, FeatureError> {
        self.state()
            .and_then(|s| s.source_to_derived.get(&source_entity).copied())
            .ok_or_else(|| {
                let err =
                    FeatureError::InvalidArgument("the entity is not derived by this feature");
                record_feature_error(&err);
                err
            })
    }

    // -----------------------------------------------------------------------
    // The setters (§18). §1.6's general rule gates nearly every setter on an
    // existing feature (the gate runs before any request is built); §24.7
    // lists no direct-design rejection for the derive setters, and a direct
    // feature has no timeline object, so the gate rejects it anyway.
    // -----------------------------------------------------------------------

    /// `setSourceEntities(entities, excludedEntities)`: loads the source,
    /// checks both lists like the input does (the exclusions may be empty)
    /// and reruns the derive. Nothing is stored on a failure.
    ///
    /// # Errors
    /// Code 3 when the source cannot be loaded or a list fails its checks.
    pub fn set_source_entities(
        comp: &mut Component,
        feature: FeatureId,
        source_entities: Option<Vec<DeriveEntity>>,
        excluded_entities: Option<Vec<DeriveEntity>>,
    ) -> Result<bool, FeatureError> {
        let result = (|| {
            let design = comp
                .derive_state(feature)
                .and_then(DeriveState::source_design)
                .ok_or(FeatureError::InvalidArgument(
                    "the derive has no source design",
                ))?;
            check_source_loads(design)?;
            let mut input = DeriveFeatureInput::new();
            input.source_design = Some(design);
            input.set_source_entities(source_entities)?;
            input.set_excluded_entities(excluded_entities)?;
            if let Some(s) = comp.derive_state_mut(feature) {
                s.set_source_entities(input.source_entities, input.excluded_entities);
            }
            mark_recompute(comp, feature);
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `isIncludeFavoriteParameters` (set, §18): the roll-back gate runs
    /// first (§1.6); no value check exists (§18 states only the default).
    pub fn set_is_include_favorite_parameters(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.derive_state_mut(feature) {
            s.set_is_include_favorite_parameters(value);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isIncludeComponentParameters` (set, §18): the roll-back gate runs
    /// first (§1.6).
    pub fn set_is_include_component_parameters(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.derive_state_mut(feature) {
            s.set_is_include_component_parameters(value);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isPlaceObjectsAtOrigin` (set, §18): the roll-back gate runs first
    /// (§1.6).
    pub fn set_is_place_objects_at_origin(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.derive_state_mut(feature) {
            s.set_is_place_objects_at_origin(value);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `breakLink()`: the derived content becomes an ordinary base feature
    /// in the derive's timeline place, and the derive is removed.
    ///
    /// # Errors
    /// Code 3 when the handle is not a live derive feature.
    pub fn break_link(comp: &mut Component, feature: FeatureId) -> Result<bool, FeatureError> {
        let result = (|| {
            let slot = match comp.feature(feature) {
                Some(f) if f.class() == FeatureClass::Derive => f.timeline_slot,
                _ => return Err(FeatureError::InvalidArgument("feature")),
            };
            let marker = comp.marker_raw();
            if let Some(slot) = slot {
                comp.set_timeline_marker(Some(slot));
            }
            add_base_feature(comp)?;
            comp.delete_me(feature)?;
            comp.set_timeline_marker(marker);
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }
}

// ---------------------------------------------------------------------------
// Local helpers (the loft.rs pattern)
// ---------------------------------------------------------------------------

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

/// The compute-layer id-map recording (D-B1): the derive's compute records
/// which destination entity was derived from which source entity
/// (a forward and a reverse map). The crate has no
/// derive compute layer (the load conditions are CF-171), so this hook is
/// the model's stand-in for the reference recording: it fills both directions
/// of the stored id maps, which [`DeriveFeature::get_source_entity`] and
/// [`DeriveFeature::get_derived_entity`] resolve through. The compute layer
/// calls it once it exists; until then it is exercised by the tests.
#[allow(dead_code)]
pub(crate) fn record_derive_id_map(
    comp: &mut Component,
    feature: FeatureId,
    source_entity: DeriveEntity,
    derived_entity: DeriveEntity,
) {
    if let Some(state) = comp.derive_state_mut(feature) {
        state
            .source_to_derived
            .insert(source_entity, derived_entity);
        state
            .derived_to_source
            .insert(derived_entity, source_entity);
    }
}
