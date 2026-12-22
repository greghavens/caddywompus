//! The extend (surface) feature family (A-L §13): the `ExtendFeatures`
//! collection, the `ExtendFeatureInput` request builder and the `ExtendFeature`
//! readback surface, modelled on the settled §13 ground truth.
//!
//! Settled facts modelled here:
//! - §13.1 `ExtendFeatures.createInput(edges, distance, extendType,
//!   isChainingEnabled = true)`: only the outer (boundary) edges of an **open**
//!   body are valid and they must all come from one body; Natural and Tangent
//!   types need a **positive** distance; Perpendicular accepts either sign;
//!   Tangent and Perpendicular need the edges to connect at end points (Natural
//!   does not); with chaining enabled every end-point-connected
//!   tangent/curvature-continuous edge is added automatically. All of these are
//!   kernel properties this layer cannot read — capture items (`UNCERTAIN.md`).
//! - §13.1 null order (§24.7 ExtendFeatures row): `createInput` checks null
//!   edges, then null distance, then `extendType` out of range (code 3 each).
//! - §13.2 `ExtendFeatureInput` defaults: `isChainingEnabled` **true**,
//!   `extendAlignment` **FreeEdges** (0; U-XT1: the constructor
//!   `Xl::Fusion::ExtendFeatureInput::ExtendFeatureInput` @ `0x1803_e6440`
//!   zeroes it and `createInput` does not set it), `extendType`
//!   **NaturalSurfaceExtendType** (0). `distance` comes from `createInput` (it
//!   has no default of its own).
//! - §24.7 extend rows: input and feature null `edges`/`distance`;
//!   `extendType` (0 to 2) and `extendAlignment` (0 to 1) out of range (the
//!   shared range helpers, §24.6); feature setters gated (§1.6).
//! - §13.3 `ExtendFeature`: `edges` (get [RB]) is a gated entity-list getter —
//!   the extended edges are usually consumed, so the marker must be before the
//!   feature to read them (§1.6). `setInputEntities(edges,
//!   isChainingEnabled = true) -> bool` [RB] applies the same edge rules.
//!   `distance -> ModelParameter` (the §24.6 role `extendDistance`); editing
//!   through a `ModelParameter` needs no roll-back (§1.6). `extendType` and
//!   `extendAlignment` are get/set [RB on set]; `isChainingEnabled` is a get.
//! - §1.6 gate order: the gate is not always the first check — several setters
//!   validate their arguments first (null arguments, enum ranges). §13 does not
//!   give the per-member order for the extend setters, so the model runs the
//!   argument checks first, then the gate (the §9.3 circular-pattern precedent)
//!   — capture item (`UNCERTAIN.md`).
//! - §23.3 default-name key: `DcSurfaceExtendFeature::make` reads
//!   `FeatureSurfaceExtend` (the `FeatureClass::Extend` default-name key).

use cw_topology::EdgeId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The enums (§2 enum table)
// ---------------------------------------------------------------------------

/// The surface-extend types (§2 enum table):
/// `NaturalSurfaceExtendType=0`, `TangentSurfaceExtendType=1`,
/// `PerpendicularSurfaceExtendType=2`. The default is **Natural** (the
/// constructor's zeroed extendType, §13.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SurfaceExtendTypes {
    /// NaturalSurfaceExtendType (0) — the default.
    #[default]
    NaturalSurfaceExtendType = 0,
    /// TangentSurfaceExtendType (1): needs a positive distance (§13.1).
    TangentSurfaceExtendType = 1,
    /// PerpendicularSurfaceExtendType (2): accepts either sign (§13.1).
    PerpendicularSurfaceExtendType = 2,
}

impl SurfaceExtendTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The shared range helper (§24.6): values 0 to 2 only.
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        value >= 0 && value <= 2
    }
}

/// The surface-extend alignments (§2 enum table): `FreeEdges=0`, `AlignEdges=1`.
/// The default is **FreeEdges** (U-XT1: the input constructor zeroes it and
/// `createInput` does not set it, §13.2); the setter rejects values above 1
/// with code 3 (§13.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SurfaceExtendAlignment {
    /// FreeEdges (0) — the default.
    #[default]
    FreeEdges = 0,
    /// AlignEdges (1).
    AlignEdges = 1,
}

impl SurfaceExtendAlignment {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The shared range helper (§24.6): values 0 to 1 only.
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        value >= 0 && value <= 1
    }
}

// ---------------------------------------------------------------------------
// The request builder (§13.2)
// ---------------------------------------------------------------------------

/// The extend request builder (§13.2): the edges, the distance, the type, the
/// chaining flag and the alignment.
///
/// Defaults (§13.2): `isChainingEnabled` true, `extendType` Natural,
/// `extendAlignment` FreeEdges. `distance` has **no** default — it comes from
/// `createInput` (a required argument), so a fresh input carries none and
/// [`add_extend`] rejects a missing distance with code 3 (modelled; the §24.7
/// extend row does not list an `add` failure — capture item, `UNCERTAIN.md`).
///
/// [`add_extend`]: crate::add_extend
#[derive(Clone, Debug)]
pub struct ExtendFeatureInput {
    /// The boundary edges (§13.1): only the outer (boundary) edges of an open
    /// body, all from one body (kernel properties this layer cannot read).
    pub(crate) edges: Vec<EdgeId>,
    /// `distance` (§13.2): signed — Natural/Tangent need a positive distance,
    /// Perpendicular accepts either sign (§13.1). No default: it comes from
    /// `createInput`.
    pub(crate) distance: Option<ValueInput>,
    /// `extendType` (§13.2): default Natural.
    pub(crate) extend_type: SurfaceExtendTypes,
    /// `isChainingEnabled` (§13.2): add the end-point-connected
    /// tangent/curvature-continuous edges automatically; default true.
    pub(crate) is_chaining_enabled: bool,
    /// `extendAlignment` (§13.2): default FreeEdges (U-XT1).
    pub(crate) extend_alignment: SurfaceExtendAlignment,
    /// The target base feature (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl Default for ExtendFeatureInput {
    fn default() -> Self {
        Self {
            edges: Vec::new(),
            distance: None,
            extend_type: SurfaceExtendTypes::default(),
            is_chaining_enabled: true,
            extend_alignment: SurfaceExtendAlignment::default(),
            target_base_feature: None,
        }
    }
}

impl ExtendFeatureInput {
    /// A fresh input with the §13.2 constructor defaults.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `edges` (get, §13.2).
    #[must_use]
    pub fn edges(&self) -> &[EdgeId] {
        &self.edges
    }

    /// `edges` (set, §13.2): a null list fails with code 3 (§24.7).
    pub fn set_edges(&mut self, edges: Option<Vec<EdgeId>>) -> Result<(), FeatureError> {
        let Some(edges) = edges else {
            return Err(FeatureError::NullArgument("edges"));
        };
        self.edges = edges;
        Ok(())
    }

    /// `distance` (get, §13.2): signed; no default (it comes from
    /// `createInput`).
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set, §13.2): a null distance fails with code 3 (§24.7).
    pub fn set_distance(&mut self, distance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.distance = Some(distance);
        Ok(())
    }

    /// `extendType` (get, §13.2): default Natural.
    #[must_use]
    pub const fn extend_type(&self) -> SurfaceExtendTypes {
        self.extend_type
    }

    /// `extendType` (set, §13.2): delegates to the raw setter, so the range
    /// check runs (§24.6).
    pub fn set_extend_type(&mut self, extend_type: SurfaceExtendTypes) -> Result<(), FeatureError> {
        self.set_extend_type_raw(extend_type.api_value())
    }

    /// `extendType` (set) from the raw API integer: the shared range helper
    /// fails every value above 2 with code 3 (§24.6).
    pub fn set_extend_type_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !SurfaceExtendTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("extendType"));
        }
        self.extend_type = match value {
            0 => SurfaceExtendTypes::NaturalSurfaceExtendType,
            1 => SurfaceExtendTypes::TangentSurfaceExtendType,
            _ => SurfaceExtendTypes::PerpendicularSurfaceExtendType,
        };
        Ok(())
    }

    /// `isChainingEnabled` (get, §13.2): default true.
    #[must_use]
    pub const fn is_chaining_enabled(&self) -> bool {
        self.is_chaining_enabled
    }

    /// `isChainingEnabled` (set, §13.2): default true.
    pub const fn set_is_chaining_enabled(&mut self, is_chaining_enabled: bool) {
        self.is_chaining_enabled = is_chaining_enabled;
    }

    /// `extendAlignment` (get, §13.2): default FreeEdges (U-XT1).
    #[must_use]
    pub const fn extend_alignment(&self) -> SurfaceExtendAlignment {
        self.extend_alignment
    }

    /// `extendAlignment` (set, §13.2): delegates to the raw setter, so the
    /// range check runs (the setter rejects values above 1 with code 3,
    /// §13.2).
    pub fn set_extend_alignment(
        &mut self,
        extend_alignment: SurfaceExtendAlignment,
    ) -> Result<(), FeatureError> {
        self.set_extend_alignment_raw(extend_alignment.api_value())
    }

    /// `extendAlignment` (set) from the raw API integer: the shared range
    /// helper fails every value above 1 with code 3 (§24.6).
    pub fn set_extend_alignment_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !SurfaceExtendAlignment::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("extendAlignment"));
        }
        self.extend_alignment = match value {
            0 => SurfaceExtendAlignment::FreeEdges,
            _ => SurfaceExtendAlignment::AlignEdges,
        };
        Ok(())
    }

    /// `targetBaseFeature` (§3 base-class member).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §3 base-class member).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

// ---------------------------------------------------------------------------
// Stored extend state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric extend feature (§13.3). Direct features
/// have no state (§6.3 state pattern): their state readbacks return null.
#[derive(Clone, Debug)]
pub struct ExtendState {
    edges: Vec<EdgeId>,
    distance: Option<ValueInput>,
    extend_type: SurfaceExtendTypes,
    is_chaining_enabled: bool,
    extend_alignment: SurfaceExtendAlignment,
    /// The §24.6 role parameter (`extendDistance`).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl ExtendState {
    fn new(input: &ExtendFeatureInput) -> Self {
        Self {
            edges: input.edges.clone(),
            distance: input.distance.clone(),
            extend_type: input.extend_type,
            is_chaining_enabled: input.is_chaining_enabled,
            extend_alignment: input.extend_alignment,
            param_ids: Vec::new(),
        }
    }

    /// Sets the §24.6 role parameter (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The edges (§13.3, gated getter).
    #[must_use]
    pub fn edges(&self) -> &[EdgeId] {
        &self.edges
    }

    /// `distance` (§13.3): signed; no default.
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `extendType` (§13.3): default Natural.
    #[must_use]
    pub const fn extend_type(&self) -> SurfaceExtendTypes {
        self.extend_type
    }

    /// `isChainingEnabled` (§13.3): default true.
    #[must_use]
    pub const fn is_chaining_enabled(&self) -> bool {
        self.is_chaining_enabled
    }

    /// `extendAlignment` (§13.3): default FreeEdges (U-XT1).
    #[must_use]
    pub const fn extend_alignment(&self) -> SurfaceExtendAlignment {
        self.extend_alignment
    }
}

// ---------------------------------------------------------------------------
// The collection (§13.1)
// ---------------------------------------------------------------------------

/// The `ExtendFeatures` collection view (§13.1): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct ExtendFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ExtendFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Extend features in creation order (§13.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Extend)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§13.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<ExtendFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(ExtendFeature::new(self.comp, id))
    }

    /// `count` (§13.1): the live Extend features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§13.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ExtendFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ExtendFeature::new(self.comp, id))
    }

    /// §13.1 `createInput(edges, distance, extendType, isChainingEnabled =
    /// true)`: the edges, the distance and the type are stored through the
    /// input; chaining defaults to true. The open-body/single-body/end-point
    /// rules and the positive-distance rule of §13.1 are kernel properties this
    /// layer cannot read (capture items, `UNCERTAIN.md`).
    #[must_use]
    pub fn create_input(
        edges: Vec<EdgeId>,
        distance: ValueInput,
        extend_type: SurfaceExtendTypes,
    ) -> ExtendFeatureInput {
        let mut input = ExtendFeatureInput::new();
        input.edges = edges;
        input.distance = Some(distance);
        input.extend_type = extend_type;
        input
    }

    /// §13.1 `createInput` from the raw API: a null edge list fails with code 3
    /// first, then a null distance, then `extendType` out of range (code 3 each;
    /// §24.7 ExtendFeatures row, settled null order).
    pub fn create_input_raw(
        edges: Option<Vec<EdgeId>>,
        distance: Option<ValueInput>,
        extend_type: i32,
        is_chaining_enabled: bool,
    ) -> Result<ExtendFeatureInput, FeatureError> {
        // The null checks run in the settled order: edges, distance, then the
        // extendType range check.
        let Some(edges) = edges else {
            return Err(FeatureError::NullArgument("edges"));
        };
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        if !SurfaceExtendTypes::in_range(extend_type) {
            return Err(FeatureError::EnumOutOfRange("extendType"));
        }
        let mut input = ExtendFeatures::create_input(
            edges,
            distance,
            match extend_type {
                0 => SurfaceExtendTypes::NaturalSurfaceExtendType,
                1 => SurfaceExtendTypes::TangentSurfaceExtendType,
                _ => SurfaceExtendTypes::PerpendicularSurfaceExtendType,
            },
        );
        input.is_chaining_enabled = is_chaining_enabled;
        Ok(input)
    }

    /// §13.1 `add(input)`: creates the extend. See [`add_extend`].
    pub fn add(
        comp: &mut Component,
        input: &mut ExtendFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_extend(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§13.1)
// ---------------------------------------------------------------------------

/// §13.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a missing distance (the one member with no default) at request
/// time (modelled; the §24.7 extend row does not list an `add` failure —
/// capture item, `UNCERTAIN.md`).
pub fn add_extend(
    comp: &mut Component,
    input: &ExtendFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_extend(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The §24.6 role of `DcSurfaceExtendFeature::make`: `extendDistance` (the
/// single role parameter; §24.6 line "Extend (`DcSurfaceExtendFeature::make`)
/// | `extendDistance`").
const EXTEND_ROLES: &[&str] = &["extendDistance"];

/// The creation checks and the feature creation (§13.1): the distance is
/// required (the one member with no default), the feature is created with the
/// §24.6 role, and the state is stored on parametric designs only.
fn create_extend(
    comp: &mut Component,
    input: &ExtendFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The distance is required: it has no default and comes from `createInput`.
    // An extend without a distance is malformed, so a missing distance fails
    // with code 3.
    if input.distance.is_none() {
        return Err(FeatureError::NullArgument("distance"));
    }

    // The request executes: the §24.6 role parameter is allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Extend, EXTEND_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Extend, EXTEND_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null.
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh extend feature is not live",
                ));
            }
        };
        let mut state = ExtendState::new(input);
        state.set_param_ids(param_ids);
        comp.set_extend_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§13.3)
// ---------------------------------------------------------------------------

/// The `ExtendFeature` readback surface (§13.3).
#[derive(Clone, Copy, Debug)]
pub struct ExtendFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ExtendFeature<'a> {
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

    fn state(&self) -> Option<&'a ExtendState> {
        self.comp.extend_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it.
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `edges` (get [RB], §13.3 + §1.6): the gated entity-list getter — the
    /// extended edges are usually consumed, so the marker must be before the
    /// feature to read them; code 3 when the marker is not immediately before
    /// the feature.
    pub fn edges(&self) -> Result<&'a [EdgeId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state().map_or(&[], ExtendState::edges))
    }

    /// `distance` (get, §13.3): the feature's `extendDistance` role
    /// `ModelParameter`. Editing through it needs no roll-back (§1.6). `None`
    /// when the feature has no such parameter (a non-parametric extend or one
    /// whose roles were not allocated).
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("extendDistance")
    }

    /// `extendType` (get, §13.3): default Natural.
    #[must_use]
    pub fn extend_type(&self) -> Option<SurfaceExtendTypes> {
        self.state().map(ExtendState::extend_type)
    }

    /// `isChainingEnabled` (get, §13.3): default true.
    #[must_use]
    pub fn is_chaining_enabled(&self) -> Option<bool> {
        self.state().map(ExtendState::is_chaining_enabled)
    }

    /// `extendAlignment` (get, §13.3): default FreeEdges (U-XT1).
    #[must_use]
    pub fn extend_alignment(&self) -> Option<SurfaceExtendAlignment> {
        self.state().map(ExtendState::extend_alignment)
    }

    /// `setInputEntities(edges, isChainingEnabled = true)` (set [RB], §13.3):
    /// the same edge rules as `createInput` (kernel properties this layer
    /// cannot read). A null edge list fails with code 3 (§24.7). The argument
    /// check runs before the gate (§1.6: several setters validate their
    /// arguments first; the §9.3 precedent — capture item, `UNCERTAIN.md`).
    /// The success return of the `-> bool` member is not settled; the model
    /// returns true (capture item, `UNCERTAIN.md`).
    ///
    /// # Errors
    /// Code 3 for a null edge list (§24.7), then for a feature that cannot be
    /// edited (§1.6).
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        edges: Option<Vec<EdgeId>>,
        is_chaining_enabled: bool,
    ) -> Result<bool, FeatureError> {
        let Some(edges) = edges else {
            return Err(FeatureError::NullArgument("edges"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.extend_state_mut(feature) {
            s.edges = edges;
            s.is_chaining_enabled = is_chaining_enabled;
        }
        Ok(true)
    }

    /// `extendType` (set [RB on set], §13.3) from the typed value: delegates to
    /// the raw setter, so the range check runs (§24.6).
    pub fn set_extend_type(
        comp: &mut Component,
        feature: FeatureId,
        extend_type: SurfaceExtendTypes,
    ) -> Result<(), FeatureError> {
        Self::set_extend_type_raw(comp, feature, extend_type.api_value())
    }

    /// `extendType` (set [RB on set], §13.3) from the raw API integer: the
    /// shared range helper fails every value above 2 with code 3 (§24.6). The
    /// value check runs before the roll-back gate (§1.6 precedent — capture
    /// item, `UNCERTAIN.md`).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value (§24.6), then for a feature that cannot
    /// be edited (§1.6).
    pub fn set_extend_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !SurfaceExtendTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("extendType"));
        }
        comp.rollback_state(feature).check()?;
        let extend_type = match value {
            0 => SurfaceExtendTypes::NaturalSurfaceExtendType,
            1 => SurfaceExtendTypes::TangentSurfaceExtendType,
            _ => SurfaceExtendTypes::PerpendicularSurfaceExtendType,
        };
        if let Some(s) = comp.extend_state_mut(feature) {
            s.extend_type = extend_type;
        }
        Ok(())
    }

    /// `extendAlignment` (set [RB on set], §13.3) from the typed value:
    /// delegates to the raw setter, so the range check runs (the setter rejects
    /// values above 1 with code 3, §13.2).
    pub fn set_extend_alignment(
        comp: &mut Component,
        feature: FeatureId,
        extend_alignment: SurfaceExtendAlignment,
    ) -> Result<(), FeatureError> {
        Self::set_extend_alignment_raw(comp, feature, extend_alignment.api_value())
    }

    /// `extendAlignment` (set [RB on set], §13.3) from the raw API integer: the
    /// shared range helper fails every value above 1 with code 3 (§24.6). The
    /// value check runs before the roll-back gate (§1.6 precedent — capture
    /// item, `UNCERTAIN.md`).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value (§24.6), then for a feature that cannot
    /// be edited (§1.6).
    pub fn set_extend_alignment_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !SurfaceExtendAlignment::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("extendAlignment"));
        }
        comp.rollback_state(feature).check()?;
        let extend_alignment = match value {
            0 => SurfaceExtendAlignment::FreeEdges,
            _ => SurfaceExtendAlignment::AlignEdges,
        };
        if let Some(s) = comp.extend_state_mut(feature) {
            s.extend_alignment = extend_alignment;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_extend};

    fn edges() -> Vec<EdgeId> {
        vec![EdgeId::new(0), EdgeId::new(1)]
    }

    fn distance() -> ValueInput {
        ValueInput::Real(0.3)
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §13.2 defaults: chaining on, Natural type, FreeEdges alignment, no
        // distance.
        let input = ExtendFeatureInput::new();
        assert!(input.is_chaining_enabled());
        assert_eq!(
            input.extend_type(),
            SurfaceExtendTypes::NaturalSurfaceExtendType
        );
        assert_eq!(input.extend_alignment(), SurfaceExtendAlignment::FreeEdges);
        assert!(input.distance().is_none());

        // §13.1 null order: edges first, then distance, then extendType out of
        // range (code 3 each; §24.7).
        let err = ExtendFeatures::create_input_raw(None, None, 0, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("edges")));
        let err = ExtendFeatures::create_input_raw(Some(edges()), None, 0, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
        let err =
            ExtendFeatures::create_input_raw(Some(edges()), Some(distance()), 3, true).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("extendType")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A negative value is also out of range (§24.6 range helper).
        let err = ExtendFeatures::create_input_raw(Some(edges()), Some(distance()), -1, true)
            .unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("extendType")));
    }

    #[test]
    fn collection_create_input_stores_members() {
        let input = ExtendFeatures::create_input(
            edges(),
            distance(),
            SurfaceExtendTypes::PerpendicularSurfaceExtendType,
        );
        assert_eq!(input.edges(), &[EdgeId::new(0), EdgeId::new(1)][..]);
        assert_eq!(input.distance(), Some(&distance()));
        assert_eq!(
            input.extend_type(),
            SurfaceExtendTypes::PerpendicularSurfaceExtendType
        );
        // Chaining defaults to true (§13.1 signature).
        assert!(input.is_chaining_enabled());
    }

    #[test]
    fn input_setters_reject_null_and_out_of_range() {
        let mut input = ExtendFeatureInput::new();
        // §24.7: null edges / distance fail with code 3; extendType above 2 and
        // extendAlignment above 1 fail with code 3 (§24.6 range helpers).
        let err = input.set_edges(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("edges")));
        let err = input.set_distance(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
        let err = input.set_extend_type_raw(3).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("extendType")));
        let err = input.set_extend_alignment_raw(2).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("extendAlignment")
        ));
        // A non-null/in-range set stores.
        input.set_edges(Some(edges())).unwrap();
        input.set_distance(Some(ValueInput::Real(0.5))).unwrap();
        input
            .set_extend_type(SurfaceExtendTypes::TangentSurfaceExtendType)
            .unwrap();
        input
            .set_extend_alignment(SurfaceExtendAlignment::AlignEdges)
            .unwrap();
        assert_eq!(input.edges().len(), 2);
        assert_eq!(input.distance(), Some(&ValueInput::Real(0.5)));
        assert_eq!(
            input.extend_type(),
            SurfaceExtendTypes::TangentSurfaceExtendType,
        );
        assert_eq!(input.extend_alignment(), SurfaceExtendAlignment::AlignEdges);
    }

    #[test]
    fn add_creates_feature_with_extend_distance_role() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The §24.6 role is allocated.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 1);
        assert_eq!(f.class(), FeatureClass::Extend);
        assert!(
            feature
                .distance()
                .is_some_and(|p| p.role() == "extendDistance")
        );
        // The state readbacks.
        assert_eq!(
            feature.extend_type(),
            Some(SurfaceExtendTypes::NaturalSurfaceExtendType)
        );
        assert!(feature.is_chaining_enabled().is_some());
        assert_eq!(
            feature.extend_alignment(),
            Some(SurfaceExtendAlignment::FreeEdges)
        );
    }

    #[test]
    fn add_without_distance_fails_code_3() {
        let mut comp = Component::new();
        // An input with no distance (the one member with no default) is
        // malformed (modelled; capture item, `UNCERTAIN.md`).
        let mut input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        input.distance = None;
        let err = add_extend(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(ExtendFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn direct_design_has_no_state_and_null_readbacks() {
        let mut comp = Component::new_direct();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // §6.3: a direct feature has no state, so its state readbacks are null.
        // The §24.6 role parameter exists on both design kinds (the shared add
        // body allocates it), so `distance` still resolves.
        assert!(feature.extend_type().is_none());
        assert!(feature.is_chaining_enabled().is_none());
        assert!(feature.extend_alignment().is_none());
        assert!(
            feature
                .distance()
                .is_some_and(|p| p.role() == "extendDistance")
        );
        // §1.6: the gated entity-list getter fails for a direct design (no
        // timeline object).
        assert_eq!(
            feature.edges().unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn gated_edges_getter_needs_rollback() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        // The marker is at the end: the feature is not rolled back, so the
        // gated getter fails with code 3 (§1.6).
        let err = ExtendFeatures::new(&comp)
            .item(0)
            .unwrap()
            .edges()
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature and the getter reads the list.
        comp.roll_to(id).unwrap();
        let got = ExtendFeatures::new(&comp).item(0).unwrap().edges().unwrap();
        assert_eq!(got, &[EdgeId::new(0), EdgeId::new(1)][..]);
    }

    #[test]
    fn set_input_entities_null_before_gate_then_stores() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        // The model runs the argument check before the gate (§1.6 precedent):
        // a null list fails first even with the marker at the end.
        let err = ExtendFeature::set_input_entities(&mut comp, id, None, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("edges")));
        // A non-null list with the marker at the end fails the gate.
        let err =
            ExtendFeature::set_input_entities(&mut comp, id, Some(edges()), true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores and returns true.
        comp.roll_to(id).unwrap();
        let ok =
            ExtendFeature::set_input_entities(&mut comp, id, Some(vec![EdgeId::new(7)]), false)
                .unwrap();
        assert!(ok);
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.edges().unwrap(), &[EdgeId::new(7)][..]);
        assert_eq!(feature.is_chaining_enabled(), Some(false));
    }

    #[test]
    fn feature_extend_type_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        // The range check runs before the gate (§1.6 precedent).
        let err = ExtendFeature::set_extend_type_raw(&mut comp, id, 3).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("extendType")));
        // An in-range value with the marker at the end fails the gate.
        let err = ExtendFeature::set_extend_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        ExtendFeature::set_extend_type_raw(&mut comp, id, 2).unwrap();
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.extend_type(),
            Some(SurfaceExtendTypes::PerpendicularSurfaceExtendType),
        );
        // The typed setter delegates to the raw one (the view is re-created
        // after the mutating call, house pattern).
        ExtendFeature::set_extend_type(&mut comp, id, SurfaceExtendTypes::TangentSurfaceExtendType)
            .unwrap();
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.extend_type(),
            Some(SurfaceExtendTypes::TangentSurfaceExtendType),
        );
    }

    #[test]
    fn feature_extend_alignment_setter_range_then_stores() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        // The range check runs before the gate (§1.6 precedent).
        let err = ExtendFeature::set_extend_alignment_raw(&mut comp, id, 2).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("extendAlignment")
        ));
        comp.roll_to(id).unwrap();
        ExtendFeature::set_extend_alignment(&mut comp, id, SurfaceExtendAlignment::AlignEdges)
            .unwrap();
        let feature = ExtendFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.extend_alignment(),
            Some(SurfaceExtendAlignment::AlignEdges)
        );
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let input =
            ExtendFeatures::create_input(edges(), distance(), SurfaceExtendTypes::default());
        let id = add_extend(&mut comp, &input).unwrap();
        let view = ExtendFeatures::new(&comp);
        assert_eq!(view.count(), 1);
        // The default name is the class name plus the running number (§23.3
        // key FeatureSurfaceExtend).
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(view.item_by_name(&name).is_some());
        assert!(view.item_by_name("Extend9999").is_none());
        assert_eq!(view.item(0).unwrap().id(), id);
        // Index out of range fails with code 3 (§1.2).
        let err = view.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}
