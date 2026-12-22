//! The derive feature family (A–L §18): the `DeriveFeatures` collection,
//! the `DeriveFeatureInput` factory product and the `DeriveFeature`
//! readback surface, modelled on the settled §18 ground truth.
//!
//! Settled facts modelled here:
//! - §18 `DeriveFeatures.createInput(sourceDesign: Design)`: a **null source
//!   design** fails with code 3; a source design that is the **same design**
//!   the derive would be created in also fails with code 3 (a design cannot
//!   derive from itself); otherwise the input is constructed (all option
//!   flags false) and **only the source design is stored** — nothing else is
//!   preset (settled from `FusionXLayer10`, `XLayerDeriveFeatures.cpp`;
//!   the constructor `Xl::Fusion::DeriveFeatureInput::DeriveFeatureInput`
//!   @ `1803c4590` zero-initializes all three option flags — U-DV1).
//! - The same-design check needs the design the derive is created in: the
//!   crate has no `Design` type, so the model gives each component one
//!   design identity ([`crate::component::DesignId`]) and compares against
//!   it (CF-164, the flat scope model).
//! - §18 `DeriveFeatureInput`: `sourceDesign` (read-only), `sourceEntities`
//!   and `excludedEntities` (Base[], get/set), and the three option flags
//!   `isIncludeFavoriteParameters`, `isIncludeComponentParameters`,
//!   `isPlaceObjectsAtOrigin` (bool, default false — U-DV1). §24.7 lists the
//!   null `sourceEntities` as an input throw site (code 3); the null
//!   `excludedEntities` follows the general null-object rule (CF-170).
//! - §18 `add(input)`: §24.7 lists the null input as a throw site (code 3).
//!   The family has no other documented `add` check: the "source document
//!   cannot be loaded" failures are load conditions (compute layer,
//!   CF-171). The feature is created with **no role parameters** (§24.6 has
//!   no Derive row; `initial_parameter_roles` has no Derive arm).
//! - §18 `DeriveFeature`: `sourceDesign`, `sourceEntities`, `excludedEntities`
//!   (get); `setSourceEntities(entities, excludedEntities) -> bool` replaces
//!   both lists together; the three flags (get/set); `breakLink() -> bool`
//!   severs the source link (the derived content becomes base features — the
//!   aftermath is U-DV2, CF-166); `documentReference` and the two entity
//!   mapping calls are not modelled at this layer (CF-167).
//! - §1.6 gates: the derive readers are **not** on the gated-getter list, so
//!   the feature getters are ungated (they return the stored value, or null
//!   for a direct feature — §6.3); nearly every setter on an existing
//!   feature is gated, so `setSourceEntities`, the three flag setters and
//!   `breakLink` run the shared roll-back gate (§24.7's breakLink request
//!   failure — status text, code 3 — is compute-layer). §24.7 lists no
//!   direct-design rejection for the derive setters (contrast the draft
//!   setters), and a direct feature has no timeline object, so the gate
//!   rejects it anyway.
//! - §1.9: the derive document reference and its source and excluded entity
//!   lists persist; the state stores the lists (the document reference is
//!   CF-167).
//! - Naming: the `Derive` class name key is `ExternalDeriveFeatureName_Short`
//!   (feature.rs: the name comes from the add-in or the source design, §18);
//!   whether the stored timeline name at creation is that label or the
//!   longer `sourceAsset` label is unsettled (§18 UNCERTAIN — trace the
//!   callers of `sourceAsset`); the model names the feature from the class
//!   default (§23.3 house pattern, CF-169). The caddywompus switch values are
//!   settled by §18: deep-derive update **on**, version rebranding **off**.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the design identity (CF-164), the entity raw handles
//! (CF-165), the breakLink aftermath (CF-166), the unmodelled document
//! reference and mapping calls (CF-167), the empty source list at `add`
//! (CF-168), the timeline name (CF-169), the null `excludedEntities` (CF-170),
//! the load-failure getter throws (CF-171) and the `setSourceEntities` bool
//! semantics (CF-172).

use cw_topology::BodyId;

use crate::assembly::OccurrenceId;
use crate::component::{Component, ComponentId, DesignId};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::PlaneId;
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The derive entities (§18)
// ---------------------------------------------------------------------------

/// One entity a derive can include or exclude (§18): BRepBody, MeshBody,
/// Sketch, ConstructionPlane, Occurrence, Component (the **root** component
/// means the whole design), FlatPattern, Canvas, "and so on". Only the four
/// kinds with crate id types carry them; MeshBody, Sketch, FlatPattern and
/// Canvas have no id type in the crate and are carried as raw `u64` handles,
/// and the open set is `Other` (CF-165: the raw `Base[]` representation is
/// unsettled).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum DeriveEntity {
    /// A BRep body.
    BRepBody(BodyId),
    /// A mesh body (no crate id type; raw handle, CF-165).
    MeshBody(u64),
    /// A sketch (no crate id type; raw handle, CF-165).
    Sketch(u64),
    /// A construction plane.
    ConstructionPlane(PlaneId),
    /// An occurrence.
    Occurrence(OccurrenceId),
    /// A component; the root component means the whole design.
    Component(ComponentId),
    /// A flat pattern (no crate id type; raw handle, CF-165).
    FlatPattern(u64),
    /// A canvas (no crate id type; raw handle, CF-165).
    Canvas(u64),
    /// Any other supported kind (§18: "and so on"); the raw handle is
    /// unsettled (CF-165).
    Other(u64),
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
    pub fn set_source_entities(
        &mut self,
        source_entities: Option<Vec<DeriveEntity>>,
    ) -> Result<(), FeatureError> {
        let Some(source_entities) = source_entities else {
            return Err(FeatureError::NullArgument("sourceEntities"));
        };
        self.source_entities = source_entities;
        Ok(())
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
    pub fn set_excluded_entities(
        &mut self,
        excluded_entities: Option<Vec<DeriveEntity>>,
    ) -> Result<(), FeatureError> {
        let Some(excluded_entities) = excluded_entities else {
            return Err(FeatureError::NullArgument("excludedEntities"));
        };
        self.excluded_entities = excluded_entities;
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
    source_entities: Vec<DeriveEntity>,
    excluded_entities: Vec<DeriveEntity>,
    is_include_favorite_parameters: bool,
    is_include_component_parameters: bool,
    is_place_objects_at_origin: bool,
    /// `breakLink` (§18, D-B4): the source link is severed. The aftermath —
    /// how many base features result, where the nodes land and whether
    /// downstream references survive — is unsettled (U-DV2, CF-166); the
    /// model stores the flag and leaves the source design and the entity
    /// lists stored.
    link_broken: bool,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl DeriveState {
    fn new(input: &DeriveFeatureInput) -> Self {
        Self {
            source_design: input.source_design,
            source_entities: input.source_entities.clone(),
            excluded_entities: input.excluded_entities.clone(),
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
/// feature is created with **no** role parameters (§24.6 has no Derive row)
/// and the state is stored on parametric designs only (the §6.3 state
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
        state.set_param_ids(param_ids);
        comp.set_derive_state(id, state);
    }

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
    // throw site is a load condition (compute layer, CF-171); the state layer
    // returns the stored value unconditionally.
    // -----------------------------------------------------------------------

    /// `sourceDesign` (get, §18): the source design; null for a direct
    /// feature.
    #[must_use]
    pub fn source_design(&self) -> Option<DesignId> {
        self.state().and_then(DeriveState::source_design)
    }

    /// `sourceEntities` (get, §18): the included entities; null for a direct
    /// feature.
    #[must_use]
    pub fn source_entities(&self) -> Option<&'a [DeriveEntity]> {
        self.state().map(DeriveState::source_entities)
    }

    /// `excludedEntities` (get, §18): the excluded entities; null for a
    /// direct feature.
    #[must_use]
    pub fn excluded_entities(&self) -> Option<&'a [DeriveEntity]> {
        self.state().map(DeriveState::excluded_entities)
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

    // -----------------------------------------------------------------------
    // The setters (§18). §1.6's general rule gates nearly every setter on an
    // existing feature (the gate runs before any request is built); §24.7
    // lists no direct-design rejection for the derive setters, and a direct
    // feature has no timeline object, so the gate rejects it anyway.
    // -----------------------------------------------------------------------

    /// `setSourceEntities(entities, excludedEntities)` (set, §18): replaces
    /// both lists together. The roll-back gate runs first; no value check
    /// exists (§24.7 lists none for the class). The edit rebuilds and
    /// re-executes, so the recompute flag is set (the §1.6 edit-request
    /// model). The `bool` return: the model returns true whenever the gate
    /// passes; what makes the original return false is unsettled (CF-172).
    pub fn set_source_entities(
        comp: &mut Component,
        feature: FeatureId,
        source_entities: Vec<DeriveEntity>,
        excluded_entities: Vec<DeriveEntity>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.derive_state_mut(feature) {
            s.set_source_entities(source_entities, excluded_entities);
        }
        mark_recompute(comp, feature);
        Ok(true)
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

    /// `breakLink()` (§18, D-B4): severs the source link; per the header the
    /// derived content is turned into base features that appear in the
    /// timeline. The model records the severed link and leaves the source
    /// design and the entity lists stored — how many base features result,
    /// where the nodes land and whether downstream references survive are
    /// unsettled (U-DV2, CF-166); the dissolve request itself
    /// (`NaFusion10` `1811ec250`, execution `181657d00`) is
    /// compute-layer, and its request failure carries the status text (§24.7,
    /// code 3).
    ///
    /// The `bool` return: §18/D-B4 settles `true` unless the request reports
    /// an error (the request is compute-layer), so the modelled break
    /// succeeds whenever the gate passes.
    pub fn break_link(comp: &mut Component, feature: FeatureId) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.derive_state_mut(feature) {
            s.mark_link_broken();
        }
        mark_recompute(comp, feature);
        Ok(true)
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

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_derive};

    /// A second component: its design identity is the foreign source design.
    fn foreign_design() -> (Component, DesignId) {
        let src = Component::new();
        let design = src.design_id();
        (src, design)
    }

    fn sample_input(comp: &Component) -> DeriveFeatureInput {
        let (_, design) = foreign_design();
        let mut input = DeriveFeatures::create_input(comp, design).unwrap();
        input
            .set_source_entities(Some(vec![
                DeriveEntity::BRepBody(BodyId::new(0)),
                DeriveEntity::BRepBody(BodyId::new(1)),
            ]))
            .unwrap();
        input
    }

    #[test]
    fn create_input_stores_only_the_source_design() {
        // §18 (U-DV1): the factory constructs the input with all option flags
        // false and only the source design stored; nothing else is preset.
        let comp = Component::new();
        let (_, design) = foreign_design();
        let input = DeriveFeatures::create_input(&comp, design).unwrap();
        assert_eq!(input.source_design(), Some(design));
        assert!(input.source_entities().is_empty());
        assert!(input.excluded_entities().is_empty());
        assert!(!input.is_include_favorite_parameters());
        assert!(!input.is_include_component_parameters());
        assert!(!input.is_place_objects_at_origin());
    }

    #[test]
    fn create_input_same_design_rejected() {
        // §18: a design cannot derive from itself — code 3.
        let comp = Component::new();
        let err = DeriveFeatures::create_input(&comp, comp.design_id()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("sourceDesign")));
        // A foreign design is accepted.
        let (_, foreign) = foreign_design();
        assert!(DeriveFeatures::create_input(&comp, foreign).is_ok());
    }

    #[test]
    fn create_input_null_source_design_rejected() {
        // §24.7 DeriveFeatures row: createInput fails with code 3 on a null
        // source design.
        let comp = Component::new();
        let err = DeriveFeatures::create_input_raw(&comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("sourceDesign")));
        // The same-design check still runs after the null check.
        let err = DeriveFeatures::create_input_raw(&comp, Some(comp.design_id())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn add_stores_state_parametric() {
        // §18: add stores the input's values; the family has no role
        // parameters (§24.6 has no Derive row).
        let mut comp = Component::new();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();
        let feature = DeriveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        comp.roll_to(id).unwrap();
        let feature = DeriveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_design(), input.source_design());
        assert_eq!(feature.source_entities().unwrap(), input.source_entities());
        assert!(feature.excluded_entities().unwrap().is_empty());
        assert!(!feature.is_include_favorite_parameters().unwrap());
        assert_eq!(DeriveFeatures::new(&comp).count(), 1);
        // §24.6: no role parameters for the family.
        assert!(feature.feature().unwrap().parameters().is_empty());
    }

    #[test]
    fn add_null_input_rejected() {
        // §24.7 DeriveFeatures row: add fails with code 3 on a null input.
        let mut comp = Component::new();
        let err = add_derive(&mut comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("input")));
        assert_eq!(DeriveFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_empty_source_entities_accepted() {
        // CF-168: §18 states no empty-list rule (§24.7 lists only the null
        // input); the model accepts an empty source list at add.
        let mut comp = Component::new();
        let input = DeriveFeatures::create_input(&comp, foreign_design().1).unwrap();
        let id = add_derive(&mut comp, Some(&input)).unwrap();
        comp.roll_to(id).unwrap();
        let feature = DeriveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_entities().unwrap(), &[][..]);
    }

    #[test]
    fn input_setters_store_and_null_checks() {
        // §18 get/set round-trip; §24.7: the null sourceEntities fails with
        // code 3; CF-170: the null excludedEntities follows the general rule.
        let comp = Component::new();
        let mut input = DeriveFeatures::create_input(&comp, foreign_design().1).unwrap();
        let entities = vec![DeriveEntity::BRepBody(BodyId::new(2))];
        input.set_source_entities(Some(entities.clone())).unwrap();
        assert_eq!(input.source_entities(), &entities[..]);
        let excluded = vec![DeriveEntity::BRepBody(BodyId::new(3))];
        input.set_excluded_entities(Some(excluded.clone())).unwrap();
        assert_eq!(input.excluded_entities(), &excluded[..]);

        let err = input.set_source_entities(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("sourceEntities")));
        let err = input.set_excluded_entities(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(
            err,
            FeatureError::NullArgument("excludedEntities")
        ));
        // The failed sets left the model unchanged.
        assert_eq!(input.source_entities(), &entities[..]);
        assert_eq!(input.excluded_entities(), &excluded[..]);

        // The three flags (U-DV1 defaults false; set round-trips).
        assert!(!input.is_include_favorite_parameters());
        input.set_is_include_favorite_parameters(true);
        assert!(input.is_include_favorite_parameters());
        input.set_is_include_component_parameters(true);
        assert!(input.is_include_component_parameters());
        input.set_is_place_objects_at_origin(true);
        assert!(input.is_place_objects_at_origin());
    }

    #[test]
    fn feature_getters_are_ungated() {
        // §1.6: the gated-getter list does not include the derive readers —
        // they read without the roll-back marker.
        let mut comp = Component::new();
        let input = sample_input(&comp);
        add_derive(&mut comp, Some(&input)).unwrap();
        // The marker sits at the end — the feature is not rolled back.
        let feature = DeriveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_entities().unwrap(), input.source_entities());
        assert!(feature.source_design().is_some());
        assert_eq!(feature.is_place_objects_at_origin(), Some(false));
    }

    #[test]
    fn direct_feature_reads_null() {
        // §6.3 state pattern: a direct feature has no state; the ungated
        // readers return null.
        let mut comp = Component::new_direct();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();
        let feature = DeriveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert!(feature.source_design().is_none());
        assert!(feature.source_entities().is_none());
        assert!(feature.excluded_entities().is_none());
        assert!(feature.is_include_favorite_parameters().is_none());
        assert!(comp.derive_state(id).is_none());
    }

    #[test]
    fn set_source_entities_is_gated_and_stores() {
        // §1.6: the setter runs the shared gate first; the marker at the end
        // leaves the model unchanged; after rollTo the edit commits, both
        // lists are replaced together and the recompute flag is set.
        let mut comp = Component::new();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();

        let err = DeriveFeature::set_source_entities(
            &mut comp,
            id,
            vec![DeriveEntity::BRepBody(BodyId::new(9))],
            Vec::new(),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The model is unchanged: the original lists are still stored.
        assert_eq!(comp.derive_state(id).unwrap().source_entities().len(), 2);

        comp.roll_to(id).unwrap();
        assert!(
            DeriveFeature::set_source_entities(
                &mut comp,
                id,
                vec![DeriveEntity::BRepBody(BodyId::new(9))],
                vec![DeriveEntity::BRepBody(BodyId::new(8))],
            )
            .unwrap()
        );
        let state = comp.derive_state(id).unwrap();
        assert_eq!(
            state.source_entities(),
            &[DeriveEntity::BRepBody(BodyId::new(9))][..]
        );
        assert_eq!(
            state.excluded_entities(),
            &[DeriveEntity::BRepBody(BodyId::new(8))][..]
        );
        assert!(comp.feature(id).unwrap().recompute_pending());
    }

    #[test]
    fn flag_setters_are_gated() {
        // §1.6: the three flag setters run the gate; a direct feature fails
        // (no timeline object).
        let mut comp = Component::new();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();

        let err =
            DeriveFeature::set_is_include_favorite_parameters(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(
            !comp
                .derive_state(id)
                .unwrap()
                .is_include_favorite_parameters()
        );

        comp.roll_to(id).unwrap();
        DeriveFeature::set_is_include_favorite_parameters(&mut comp, id, true).unwrap();
        DeriveFeature::set_is_include_component_parameters(&mut comp, id, true).unwrap();
        DeriveFeature::set_is_place_objects_at_origin(&mut comp, id, true).unwrap();
        let state = comp.derive_state(id).unwrap();
        assert!(state.is_include_favorite_parameters());
        assert!(state.is_include_component_parameters());
        assert!(state.is_place_objects_at_origin());

        // A direct design: the gate rejects (no timeline object).
        let mut direct = Component::new_direct();
        let did = add_derive(&mut direct, Some(&input)).unwrap();
        assert!(DeriveFeature::set_is_include_favorite_parameters(&mut direct, did, true).is_err());
    }

    #[test]
    fn break_link_is_gated_and_flags() {
        // §18/D-B4: breakLink severs the link (the model records the flag;
        // the aftermath is CF-166); the gate runs first.
        let mut comp = Component::new();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();

        let err = DeriveFeature::break_link(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(!comp.derive_state(id).unwrap().link_broken());

        comp.roll_to(id).unwrap();
        assert!(DeriveFeature::break_link(&mut comp, id).unwrap());
        let state = comp.derive_state(id).unwrap();
        assert!(state.link_broken());
        // The source design and the entity lists stay stored (CF-166).
        assert!(state.source_design().is_some());
        assert_eq!(state.source_entities().len(), 2);
        assert!(comp.feature(id).unwrap().recompute_pending());
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2); itemByName exact match only.
        let mut comp = Component::new();
        let input = sample_input(&comp);
        add_derive(&mut comp, Some(&input)).unwrap();
        add_derive(&mut comp, Some(&input)).unwrap();
        let err = DeriveFeatures::new(&comp).item(2).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        assert_eq!(DeriveFeatures::new(&comp).count(), 2);
        let name = comp
            .feature(DeriveFeatures::new(&comp).item(1).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(DeriveFeatures::new(&comp).item_by_name(&name).is_some());
        assert!(DeriveFeatures::new(&comp).item_by_name("nope").is_none());
    }

    #[test]
    fn class_identity_and_default_name() {
        // Derive keeps its settled index 22; COUNT is now 39 (the
        // Trim/Unstitch/Untrim additions). class_type is the settled §1.10
        // string; §1.3 lists DeriveFeature among the proxyable classes. The
        // timeline name comes from the class default (§23.3 house pattern;
        // the naming source is unsettled — CF-169).
        assert_eq!(FeatureClass::Derive.index(), 22);
        assert_eq!(FeatureClass::COUNT, 39);
        assert_eq!(
            FeatureClass::Derive.class_type(),
            "adsk::fusion::DeriveFeature"
        );
        assert!(FeatureClass::Derive.is_proxyable());
        assert_eq!(
            FeatureClass::Derive.default_name_key(),
            "ExternalDeriveFeatureName_Short"
        );
        let mut comp = Component::new();
        let input = sample_input(&comp);
        let id = add_derive(&mut comp, Some(&input)).unwrap();
        assert_eq!(comp.feature(id).unwrap().name(), "Derive1");
    }
}
