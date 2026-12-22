//! The chamfer family (§8, m-z §16.1–16.2).
//!
//! The model covers the settled API surface:
//!
//! - [`ChamferCornerTypes`] / [`ChamferTypes`]: the two settled enums (§2);
//! - [`ChamferFeatureInput`]: the input (§8.2) — `cornerType` defaults to
//!   `ChamferCornerType` (0) and `isTangentChain` to true (U-CH2, the
//!   constructor); the retired input members (`edges`, `setTo*`,
//!   `isTangentChain`) are modelled with their settled §24.7 null checks;
//! - [`ChamferEdgeSetInput`] and its three kinds (§8.2–8.3): the input-side edge
//!   set and its sub-collection;
//! - [`ChamferState`]: the per-feature stored state (§8.5);
//! - [`ChamferEdgeSet`] / [`ChamferEdgeSets`]: the feature-side set and the
//!   collection (§8.3–8.4) — the three adds return bool and are **[RB]** on a
//!   feature;
//! - [`ChamferFeature`] / [`ChamferFeatures`]: the typed handle and collection
//!   (§8.1, §8.5), including the retired single-type members with the settled
//!   failure codes (§24.7, U-CH1).
//!
//! The chamfer compute ([`Component::compute_chamfer`]) removes the chamfer from
//! the registered body that owns the chamfered edges; see
//! [`crate::compute::compute_blend`].

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::fillet::BlendEntity;
use crate::parameter::ParamId;

// ---------------------------------------------------------------------------
// Enums (§2)
// ---------------------------------------------------------------------------

/// `ChamferCornerTypes` (§2): the corner treatment where several chamfered edges
/// meet at a vertex. `ChamferFeature.cornerType` reports it; the input default is
/// `ChamferCornerType` (0), settled (U-CH2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum ChamferCornerTypes {
    /// ChamferCornerType (0): the default.
    #[default]
    ChamferCornerType = 0,
    /// MiterCornerType (1).
    MiterCornerType = 1,
    /// BlendCornertype (2) — note the lower-case `t`; the identifier is spelled
    /// exactly this way (§2).
    BlendCornertype = 2,
}

impl ChamferCornerTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The corner a raw value becomes when the chamfer is built: 1 is a miter,
    /// 2 a blend, and every other value (0, negatives, anything past 2) the
    /// plain chamfer corner. There is no range check anywhere.
    #[must_use]
    pub const fn from_applied_value(value: i32) -> Self {
        match value {
            1 => Self::MiterCornerType,
            2 => Self::BlendCornertype,
            _ => Self::ChamferCornerType,
        }
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ChamferCornerType),
            1 => Some(Self::MiterCornerType),
            2 => Some(Self::BlendCornertype),
            _ => None,
        }
    }
}

/// `ChamferTypes` (§2): the retired single-type discriminant (§8.5
/// `chamferType`). The comment on the API member names the variants `EqualDistanceType`
/// and so on (§2 note); the settled identifiers are the ones below.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum ChamferTypes {
    /// EqualDistanceChamferType (0).
    #[default]
    EqualDistanceChamferType = 0,
    /// TwoDistancesChamferType (1): the direct two-distance feature returned 1
    /// (U-CH4).
    TwoDistancesChamferType = 1,
    /// DistanceAndAngleChamferType (2).
    DistanceAndAngleChamferType = 2,
}

impl ChamferTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::EqualDistanceChamferType),
            1 => Some(Self::TwoDistancesChamferType),
            2 => Some(Self::DistanceAndAngleChamferType),
            _ => None,
        }
    }
}

/// The edge-set kind (§8.3): the three `add*ChamferEdgeSet` builders, identical on
/// the input and on a feature (**[RB]** on a feature; each returns bool).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum ChamferEdgeSetKind {
    /// Equal distance: one value for both sides.
    #[default]
    EqualDistance,
    /// Two distances (m-z §16.1): `distanceOne` lies along the face on the **left**
    /// of the edge and `distanceTwo` along the face on the **right** (relative to
    /// the edge direction, U-CH3); `isFlipped` swaps which side gets which value.
    TwoDistances,
    /// Distance and angle: the distance lies along the right face and the angle
    /// leans toward the left face; the angle cannot be negative (a geometry
    /// convention, §8.2 — not an API add-time check).
    DistanceAndAngle,
}

impl ChamferEdgeSetKind {
    /// The retired single-type discriminant this kind corresponds to (§8.5).
    #[must_use]
    pub const fn chamfer_type(self) -> ChamferTypes {
        match self {
            Self::EqualDistance => ChamferTypes::EqualDistanceChamferType,
            Self::TwoDistances => ChamferTypes::TwoDistancesChamferType,
            Self::DistanceAndAngle => ChamferTypes::DistanceAndAngleChamferType,
        }
    }
}

// ---------------------------------------------------------------------------
// The §24.6 parameter roles
// ---------------------------------------------------------------------------

/// The §24.6 parameter roles one edge set creates at `add`, in creation order
/// (the last three contain a space exactly as shown): equal distance is
/// `Distance`; two distances are `Distance 1` then `Distance 2`;
/// distance-and-angle is `Distance` then `Rotate Angle` (an angle). The sets are
/// built in input order, and an edit that changes a set's kind gives the kept
/// parameter the new kind's role.
fn edge_set_roles(kind: ChamferEdgeSetKind) -> &'static [&'static str] {
    match kind {
        ChamferEdgeSetKind::EqualDistance => &["Distance"],
        ChamferEdgeSetKind::TwoDistances => &["Distance 1", "Distance 2"],
        ChamferEdgeSetKind::DistanceAndAngle => &["Distance", "Rotate Angle"],
    }
}

// ---------------------------------------------------------------------------
// ChamferEdgeSetInput (§8.2–8.3) and its sub-collection
// ---------------------------------------------------------------------------

/// `ChamferEdgeSetInput` and its three subclasses: the input-side edge set. One
/// struct with a [`ChamferEdgeSetKind`] discriminant; the kind-specific getters
/// return `None` for the wrong kind (the API's separate classes are the typed
/// views of this one record).
///
/// Settled setters (§24.7): every value argument rejects only a null value
/// (code 3) — no range check lives at this layer (§24.7 general rules: the
/// ValueInput arguments are checked only for null at `add`; "the angle cannot be
/// negative" is a geometry convention, §8.2).
#[derive(Clone, Debug)]
pub struct ChamferEdgeSetInput {
    kind: ChamferEdgeSetKind,
    entities: Vec<BlendEntity>,
    // The tangent-chain flag passed to the `add*ChamferEdgeSet` builders (§8.3);
    // carried onto the feature-side set (§8.4 `isTangentChain`). With
    // `isTangentChain`, tangent-connected edges are added (§8.3).
    is_tangent_chain: bool,
    // EqualDistanceChamferEdgeSetInput / DistanceAndAngleChamferEdgeSetInput: the
    // single distance (EqualDistance), and the distance of DistanceAndAngle.
    distance: Option<ValueInput>,
    // TwoDistancesChamferEdgeSetInput (m-z §16.1).
    distance_one: Option<ValueInput>,
    distance_two: Option<ValueInput>,
    // DistanceAndAngleChamferEdgeSetInput: a real angle is in radians; a bare
    // string uses the document's angle units (§8.2).
    angle: Option<ValueInput>,
    // TwoDistances / DistanceAndAngle: `isFlipped` swaps which side gets which
    // value (§8.3).
    is_flipped: bool,
}

impl ChamferEdgeSetInput {
    /// A fresh input of `kind`: no entities, tangent chain false, no flip.
    pub fn new(kind: ChamferEdgeSetKind) -> Self {
        Self {
            kind,
            entities: Vec::new(),
            is_tangent_chain: false,
            distance: None,
            distance_one: None,
            distance_two: None,
            angle: None,
            is_flipped: false,
        }
    }

    /// The edge-set kind.
    #[must_use]
    pub const fn kind(&self) -> ChamferEdgeSetKind {
        self.kind
    }

    /// `entities` (get/set): edges, faces (all their edges) and features (all their
    /// edges) mix freely (§8.3).
    #[must_use]
    pub fn entities(&self) -> &[BlendEntity] {
        &self.entities
    }

    pub fn set_entities(&mut self, entities: Vec<BlendEntity>) {
        self.entities = entities;
    }

    /// `isTangentChain` (§8.3): with the flag, tangent-connected edges are added.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    pub const fn set_is_tangent_chain(&mut self, value: bool) {
        self.is_tangent_chain = value;
    }

    /// `isFlipped` (§8.3): swaps which side gets which value.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    pub const fn set_is_flipped(&mut self, value: bool) {
        self.is_flipped = value;
    }

    /// `distance` (EqualDistance and DistanceAndAngle; get/set).
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set, §24.7): null fails code 3; no range check at this layer.
    pub fn set_distance(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.distance = Some(value);
        Ok(())
    }

    /// `distanceOne` (TwoDistances; get/set): the distance along the face on the
    /// **left** of the edge (U-CH3).
    #[must_use]
    pub const fn distance_one(&self) -> Option<&ValueInput> {
        self.distance_one.as_ref()
    }

    /// `distanceOne` (set, §24.7): null fails code 3.
    pub fn set_distance_one(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("distanceOne"));
        };
        self.distance_one = Some(value);
        Ok(())
    }

    /// `distanceTwo` (TwoDistances; get/set): the distance along the face on the
    /// **right** of the edge (U-CH3).
    #[must_use]
    pub const fn distance_two(&self) -> Option<&ValueInput> {
        self.distance_two.as_ref()
    }

    /// `distanceTwo` (set, §24.7): null fails code 3.
    pub fn set_distance_two(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("distanceTwo"));
        };
        self.distance_two = Some(value);
        Ok(())
    }

    /// `angle` (DistanceAndAngle; get/set): a real angle is in radians; a bare
    /// string uses the document's angle units (§8.2).
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `angle` (set, §24.7): null fails code 3. The angle cannot be negative is a
    /// geometry convention (§8.2), not an add-time check.
    pub fn set_angle(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("angle"));
        };
        self.angle = Some(value);
        Ok(())
    }
}

/// `ChamferEdgeSetInputs`: the input-side edge-set sub-collection (the API member
/// is `ChamferFeatureInput.chamferEdgeSets`, §8.2 — the model splits the input and
/// the feature-side collection like the fillet lane's `FilletEdgeSetInputs` /
/// `FilletEdgeSets`). Order is the creation order.
#[derive(Clone, Debug, Default)]
pub struct ChamferEdgeSetInputs {
    inputs: Vec<ChamferEdgeSetInput>,
}

impl ChamferEdgeSetInputs {
    fn new() -> Self {
        Self::default()
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.inputs.len()
    }

    /// `item(index)`: `None` when out of range (no error; the shared §1.2 pattern
    /// does not apply to input-side sub-collections).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&ChamferEdgeSetInput> {
        self.inputs.get(index)
    }

    /// The stored inputs in creation order.
    #[must_use]
    pub fn as_slice(&self) -> &[ChamferEdgeSetInput] {
        &self.inputs
    }

    /// `addEqualDistanceChamferEdgeSet(edges, distance, isTangentChain)` (§8.3):
    /// the input-side form appends the set and returns its index. Null arguments
    /// are unrepresentable in the reference form (§24.7's null checks are the
    /// feature-side/gated forms' job).
    pub fn add_equal_distance_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        distance: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::EqualDistance);
        input.set_entities(entities);
        input.distance = Some(distance);
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }

    /// `addTwoDistancesChamferEdgeSet(edges, distanceOne, distanceTwo, isFlipped,
    /// isTangentChain)` (§8.3, m-z §16.1).
    pub fn add_two_distances_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        distance_one: ValueInput,
        distance_two: ValueInput,
        is_flipped: bool,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::TwoDistances);
        input.set_entities(entities);
        input.distance_one = Some(distance_one);
        input.distance_two = Some(distance_two);
        input.is_flipped = is_flipped;
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }

    /// `addDistanceAndAngleChamferEdgeSet(edges, distance, angle, isFlipped,
    /// isTangentChain)` (§8.3).
    pub fn add_distance_and_angle_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        distance: ValueInput,
        angle: ValueInput,
        is_flipped: bool,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::DistanceAndAngle);
        input.set_entities(entities);
        input.distance = Some(distance);
        input.angle = Some(angle);
        input.is_flipped = is_flipped;
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }
}

// ---------------------------------------------------------------------------
// The retired input single-type setting (§8.2)
// ---------------------------------------------------------------------------

/// The retired single-type setting of the input (§8.2 `setToEqualDistance` /
/// `setToTwoDistances` / `setToDistanceAndAngle`): one chamfer type for all edges.
/// The setters reject null values with code 3 (§24.7). The setting is used only
/// when the retired input `edges` were set: `add` then ignores the edge sets and
/// builds one set from the retired edges and this setting.
#[derive(Clone, Debug)]
pub enum LegacyChamferSetting {
    /// `setToEqualDistance(distance)`.
    EqualDistance(ValueInput),
    /// `setToTwoDistances(distanceOne, distanceTwo)`.
    TwoDistances(ValueInput, ValueInput),
    /// `setToDistanceAndAngle(distance, angle)`.
    DistanceAndAngle(ValueInput, ValueInput),
}

// ---------------------------------------------------------------------------
// ChamferFeatureInput (§8.2)
// ---------------------------------------------------------------------------

/// `ChamferFeatureInput` (§8.2): the current way to define a chamfer. Add edge
/// sets through [`chamfer_edge_sets`](Self::chamfer_edge_sets).
///
/// Defaults (U-CH2, settled): the constructor zeroes `cornerType`
/// (default [`ChamferCornerTypes::ChamferCornerType`]) and sets `isTangentChain`
/// true; the retired `createInput(edges, isTangentChain)` factory then stores its
/// argument, `createInput2` keeps true.
///
/// Geometry conventions (§8.2, U-CH3): `distanceOne` lies along the face on the
/// **left** of the edge and `distanceTwo` along the face on the **right** (relative
/// to the edge direction); the distance-and-angle distance lies along the right
/// face and the angle leans toward the left face. **The angle cannot be negative**
/// (a geometry convention, not an API check). In the reference kernel the two
/// distances swap when the edge is reversed (reversing swaps the chamfer's two
/// range values and nothing else).
#[derive(Clone, Debug)]
pub struct ChamferFeatureInput {
    chamfer_edge_sets: ChamferEdgeSetInputs,
    // The raw corner value as set; `add` maps it (see
    // [`ChamferCornerTypes::from_applied_value`]).
    corner_type: i32,
    is_tangent_chain: bool,
    // RETIRED `edges` (§8.2): the getter reports code 2 if unset;
    // the setter rejects a null assignment with code 3 (the
    // reference form cannot carry null) and otherwise retains the collection.
    edges: Option<Vec<BlendEntity>>,
    // The retired `setTo*` single-type setting (§8.2), if any.
    legacy_setting: Option<LegacyChamferSetting>,
    target_base_feature: Option<FeatureId>,
}

impl ChamferFeatureInput {
    fn new() -> Self {
        Self {
            chamfer_edge_sets: ChamferEdgeSetInputs::new(),
            // U-CH2: the ctor zeroes cornerType and sets isTangentChain true.
            corner_type: 0,
            is_tangent_chain: true,
            edges: None,
            legacy_setting: None,
            target_base_feature: None,
        }
    }

    /// `chamferEdgeSets` (§8.2): add the edge sets here.
    #[must_use]
    pub const fn chamfer_edge_sets(&self) -> &ChamferEdgeSetInputs {
        &self.chamfer_edge_sets
    }

    pub fn chamfer_edge_sets_mut(&mut self) -> &mut ChamferEdgeSetInputs {
        &mut self.chamfer_edge_sets
    }

    /// `cornerType` (get, §8.2): default `ChamferCornerType` (0), U-CH2; the
    /// corner the stored raw value becomes when the chamfer is built.
    #[must_use]
    pub const fn corner_type(&self) -> ChamferCornerTypes {
        ChamferCornerTypes::from_applied_value(self.corner_type)
    }

    /// `cornerType` (set, §8.2).
    pub const fn set_corner_type(&mut self, value: ChamferCornerTypes) {
        self.corner_type = value.api_value();
    }

    /// The raw `cornerType` integer as stored.
    #[must_use]
    pub const fn corner_type_raw(&self) -> i32 {
        self.corner_type
    }

    /// `cornerType` (set) with a raw integer: stored as given and never
    /// rejected; `add` maps it with [`ChamferCornerTypes::from_applied_value`].
    pub const fn set_corner_type_raw(&mut self, value: i32) -> bool {
        self.corner_type = value;
        true
    }

    /// `isTangentChain` (get, §8.2 RETIRED row): default true (U-CH2).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set, §8.2): the retired factory stores its argument.
    pub const fn set_is_tangent_chain(&mut self, value: bool) {
        self.is_tangent_chain = value;
    }

    /// RETIRED `edges` (get, §8.2): reports code 2 if unset.
    pub fn edges(&self) -> Result<&[BlendEntity], FeatureError> {
        self.edges
            .as_deref()
            .ok_or(FeatureError::InternalValidation(
                "the chamfer input has no edges",
            ))
    }

    /// RETIRED `edges` (set, §8.2): rejects a null assignment with code 3
    /// (unrepresentable in the reference form) and otherwise
    /// retains the supplied collection.
    pub fn set_edges(&mut self, entities: Vec<BlendEntity>) {
        self.edges = Some(entities);
    }

    /// RETIRED `setToEqualDistance(distance)` (§8.2): null fails code 3 (§24.7).
    pub fn set_to_equal_distance(
        &mut self,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.legacy_setting = Some(LegacyChamferSetting::EqualDistance(distance));
        Ok(true)
    }

    /// RETIRED `setToTwoDistances(distanceOne, distanceTwo)` (§8.2): a null
    /// distance fails code 3 (§24.7).
    pub fn set_to_two_distances(
        &mut self,
        distance_one: Option<ValueInput>,
        distance_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let (Some(distance_one), Some(distance_two)) = (distance_one, distance_two) else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.legacy_setting = Some(LegacyChamferSetting::TwoDistances(
            distance_one,
            distance_two,
        ));
        Ok(true)
    }

    /// RETIRED `setToDistanceAndAngle(distance, angle)` (§8.2): a null distance or
    /// angle fails code 3 (§24.7).
    pub fn set_to_distance_and_angle(
        &mut self,
        distance: Option<ValueInput>,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let (Some(distance), Some(angle)) = (distance, angle) else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.legacy_setting = Some(LegacyChamferSetting::DistanceAndAngle(distance, angle));
        Ok(true)
    }

    /// The retired single-type setting, if one was stored (used by `add` only
    /// with the retired input `edges`).
    #[must_use]
    pub const fn legacy_setting(&self) -> Option<&LegacyChamferSetting> {
        self.legacy_setting.as_ref()
    }

    /// `targetBaseFeature` (§1.4).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

// ---------------------------------------------------------------------------
// Feature-side edge set and state (§8.4–8.5)
// ---------------------------------------------------------------------------

/// `ChamferState` (§8.5): the stored chamfer state of a live chamfer feature.
#[derive(Clone, Debug)]
pub struct ChamferState {
    corner_type: ChamferCornerTypes,
    // U-CH2: the legacy input flag (`createInput` stores its argument,
    // `createInput2` keeps true); U-CH1: a mixed-set chamfer reads chain true.
    is_tangent_chain: bool,
    edge_sets: Vec<ChamferEdgeSet>,
    // Whether the chamfer belongs to a parametric design. A direct chamfer keeps
    // its sets for the compute and the retired type read, but exposes no
    // parametric state.
    parametric: bool,
}

impl ChamferState {
    fn new(corner_type: ChamferCornerTypes, is_tangent_chain: bool) -> Self {
        Self {
            corner_type,
            is_tangent_chain,
            edge_sets: Vec::new(),
            parametric: true,
        }
    }

    /// Whether the chamfer belongs to a parametric design.
    #[must_use]
    pub const fn is_parametric(&self) -> bool {
        self.parametric
    }

    /// `cornerType` (§8.5): the corner treatment.
    #[must_use]
    pub const fn corner_type(&self) -> ChamferCornerTypes {
        self.corner_type
    }

    /// The legacy `isTangentChain` flag (§8.5 RETIRED row).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `edgeSets` (§8.5): the ordered edge sets.
    #[must_use]
    pub fn edge_sets(&self) -> &[ChamferEdgeSet] {
        &self.edge_sets
    }
}

/// `ChamferEdgeSet` (§8.4) and its subclasses: the feature-side edge set. The
/// parameters are allocated at `add` in the §24.6 order; `distance`, `distanceOne`,
/// `distanceTwo` and `angle` read back as [`ModelParameter`](crate::parameter::ModelParameter)
/// through the ids below (the fillet precedent exposes the ids, not the live view).
#[derive(Clone, Debug)]
pub struct ChamferEdgeSet {
    kind: ChamferEdgeSetKind,
    entities: Vec<BlendEntity>,
    is_tangent_chain: bool,
    is_flipped: bool,
    // EqualDistance and DistanceAndAngle: the `Distance` parameter.
    distance_param: Option<ParamId>,
    // TwoDistances: the `Distance 1` / `Distance 2` parameters.
    distance_one_param: Option<ParamId>,
    distance_two_param: Option<ParamId>,
    // DistanceAndAngle: the `Rotate Angle` parameter.
    angle_param: Option<ParamId>,
}

impl ChamferEdgeSet {
    /// Builds a feature-side edge set from its input and the parameter ids allocated
    /// for it (in the §24.6 order for `kind`).
    fn from_input(input: &ChamferEdgeSetInput, params: &[ParamId]) -> Self {
        let mut it = params.iter().copied();
        let mut set = Self {
            kind: input.kind,
            entities: input.entities.clone(),
            is_tangent_chain: input.is_tangent_chain,
            is_flipped: input.is_flipped,
            distance_param: None,
            distance_one_param: None,
            distance_two_param: None,
            angle_param: None,
        };
        match input.kind {
            ChamferEdgeSetKind::EqualDistance => set.distance_param = it.next(),
            ChamferEdgeSetKind::TwoDistances => {
                set.distance_one_param = it.next();
                set.distance_two_param = it.next();
            }
            ChamferEdgeSetKind::DistanceAndAngle => {
                set.distance_param = it.next();
                set.angle_param = it.next();
            }
        }
        set
    }

    /// The edge-set kind.
    #[must_use]
    pub const fn kind(&self) -> ChamferEdgeSetKind {
        self.kind
    }

    /// `edges` (get/set **[RB]**, §8.4).
    #[must_use]
    pub fn entities(&self) -> &[BlendEntity] {
        &self.entities
    }

    /// `isTangentChain` (get, §8.4).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// The ungated write of `isTangentChain` (§8.4): the **[RB]**-gated associated
    /// function on [`ChamferEdgeSets`] runs the roll-back gate and calls this.
    pub fn apply_is_tangent_chain(&mut self, value: bool) {
        self.is_tangent_chain = value;
    }

    /// `isFlipped` (get, §8.4 — TwoDistances and DistanceAndAngle; the flag exists
    /// on every kind's record but only reads meaningfully on those two).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// The ungated write of `isFlipped` (§8.4): the **[RB]**-gated associated
    /// function runs the roll-back gate and calls this.
    pub fn apply_is_flipped(&mut self, value: bool) {
        self.is_flipped = value;
    }

    /// `distance -> ModelParameter` (EqualDistance and DistanceAndAngle, §8.4):
    /// the `Distance` parameter.
    #[must_use]
    pub const fn distance_param(&self) -> Option<ParamId> {
        self.distance_param
    }

    /// `distanceOne -> ModelParameter` (TwoDistances, m-z §16.1): the `Distance 1`
    /// parameter.
    #[must_use]
    pub const fn distance_one_param(&self) -> Option<ParamId> {
        self.distance_one_param
    }

    /// `distanceTwo -> ModelParameter` (TwoDistances, m-z §16.1): the `Distance 2`
    /// parameter.
    #[must_use]
    pub const fn distance_two_param(&self) -> Option<ParamId> {
        self.distance_two_param
    }

    /// `angle -> ModelParameter` (DistanceAndAngle, §8.4): the `Rotate Angle`
    /// parameter.
    #[must_use]
    pub const fn angle_param(&self) -> Option<ParamId> {
        self.angle_param
    }

    /// Every parameter this set owns (freed with the set on `deleteMe`).
    fn all_param_ids(&self) -> Vec<ParamId> {
        [
            self.distance_param,
            self.distance_one_param,
            self.distance_two_param,
            self.angle_param,
        ]
        .into_iter()
        .flatten()
        .collect()
    }
}

// ---------------------------------------------------------------------------
// The build helper (§24.6)
// ---------------------------------------------------------------------------

/// Builds one feature-side edge set from its input (§24.6): the set's parameters
/// are allocated in the settled creation order (the roles of [`edge_set_roles`]),
/// the settled expressions overwrite the "0" placeholders, and the parameter ids
/// are registered on the feature so [`ChamferEdgeSet`'s `deleteMe`] and
/// [`Component::delete_me`] free them with it.
///
/// §24.7's general rules: the ValueInput arguments are checked **only for null** at
/// this layer — no range check lives here ("the angle cannot be negative" is a
/// geometry convention, §8.2). A distance the body cannot take fails the
/// compute instead.
fn build_chamfer_edge_set(
    comp: &mut Component,
    feature: FeatureId,
    input: &ChamferEdgeSetInput,
) -> Result<ChamferEdgeSet, FeatureError> {
    check_chamfer_edge_set(input)?;
    build_checked_edge_set(comp, feature, input)
}

/// The internal sanity check of an edge-set input: every value the kind requires
/// is present (the input setters null-check; this guards the direct-record path).
fn check_chamfer_edge_set(input: &ChamferEdgeSetInput) -> Result<(), FeatureError> {
    match input.kind {
        ChamferEdgeSetKind::EqualDistance | ChamferEdgeSetKind::DistanceAndAngle => {
            if input.distance.is_none() {
                return Err(FeatureError::InternalValidation(
                    "chamfer edge set without a distance",
                ));
            }
        }
        ChamferEdgeSetKind::TwoDistances => {
            if input.distance_one.is_none() || input.distance_two.is_none() {
                return Err(FeatureError::InternalValidation(
                    "two-distances chamfer edge set without a distance",
                ));
            }
        }
    }
    if input.kind == ChamferEdgeSetKind::DistanceAndAngle && input.angle.is_none() {
        return Err(FeatureError::InternalValidation(
            "distance-and-angle chamfer edge set without an angle",
        ));
    }
    Ok(())
}

/// Allocates and fills the parameters of a checked edge-set input.
fn build_checked_edge_set(
    comp: &mut Component,
    feature: FeatureId,
    input: &ChamferEdgeSetInput,
) -> Result<ChamferEdgeSet, FeatureError> {
    // The §24.6 parameters of this set, in creation order.
    let roles = edge_set_roles(input.kind);
    let mut params = Vec::with_capacity(roles.len());
    for role in roles {
        let pid = comp.allocate_param(role, "0");
        params.push(pid);
    }

    // The settled expressions overwrite the "0" placeholders (§24.6).
    let mut it = params.iter().copied();
    match input.kind {
        ChamferEdgeSetKind::EqualDistance => {
            if let (Some(pid), Some(distance)) = (it.next(), input.distance.as_ref()) {
                comp.write_value(pid, distance);
            }
        }
        ChamferEdgeSetKind::TwoDistances => {
            if let (Some(pid), Some(distance)) = (it.next(), input.distance_one.as_ref()) {
                comp.write_value(pid, distance);
            }
            if let (Some(pid), Some(distance)) = (it.next(), input.distance_two.as_ref()) {
                comp.write_value(pid, distance);
            }
        }
        ChamferEdgeSetKind::DistanceAndAngle => {
            if let (Some(pid), Some(distance)) = (it.next(), input.distance.as_ref()) {
                comp.write_value(pid, distance);
            }
            if let (Some(pid), Some(angle)) = (it.next(), input.angle.as_ref()) {
                comp.write_value(pid, angle);
            }
        }
    }

    // The parameters belong to the feature: they are freed with it.
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.extend(params.iter().copied());
    }

    Ok(ChamferEdgeSet::from_input(input, &params))
}

/// Marks the feature for recompute (finding 3): every settled edit sets the flag.
fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

/// Frees parameters a chamfer owned: they leave the registry (the names stay
/// burned, U-GEN4) and the feature's parameter list.
fn free_params(comp: &mut Component, feature: FeatureId, pids: &[ParamId]) {
    for pid in pids {
        comp.remove_param(*pid);
    }
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.retain(|pid| !pids.contains(pid));
    }
}

/// The retired single-type setters rebuild the chamfer from a single-type
/// input, which carries the plain corner and no flip.
fn reset_corner_and_flip(comp: &mut Component, feature: FeatureId) {
    if let Some(state) = comp.chamfer_state_mut(feature) {
        state.corner_type = ChamferCornerTypes::ChamferCornerType;
        for set in &mut state.edge_sets {
            set.is_flipped = false;
        }
    }
}

// ---------------------------------------------------------------------------
// ChamferEdgeSets (§8.3): the feature-side edge-set collection
// ---------------------------------------------------------------------------

/// `ChamferEdgeSets` (§8.3): the edge-set sub-collection of an existing chamfer
/// feature. Reads run through the handle; every add is **[RB]** and the add
/// methods are associated functions taking `&mut Component` (the hole pattern) —
/// each runs the roll-back gate **first**, then the same argument checks as the
/// input side (§24.7). Each add returns bool (§8.3): `Ok(true)` on success; the
/// settled failures ride with the error (the API's `false` has no settled distinct
/// condition beyond the checked arguments).
#[derive(Clone, Copy, Debug)]
pub struct ChamferEdgeSets<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ChamferEdgeSets<'a> {
    fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§8.3).
    pub fn count(&self) -> usize {
        self.comp
            .chamfer_state(self.feature)
            .map_or(0, |state| state.edge_sets.len())
    }

    /// `item(index)` (§8.3): out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<&'a ChamferEdgeSet, FeatureError> {
        let Some(state) = self.comp.chamfer_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.edge_sets.get(index).ok_or(FeatureError::BadIndex)
    }

    /// The stored sets in creation order (§8.3).
    pub fn items(&self) -> Vec<&'a ChamferEdgeSet> {
        self.comp
            .chamfer_state(self.feature)
            .map_or_else(Vec::new, |state| state.edge_sets.iter().collect())
    }

    /// The `edges` read of the set at `index` (§8.4): gated, so it fails with
    /// code 3 unless the design is rolled back to the chamfer. The set's
    /// `isFlipped` and `isTangentChain` reads are not gated.
    pub fn edges(&self, index: usize) -> Result<&'a [BlendEntity], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.item(index)?.entities())
    }

    /// `addEqualDistanceChamferEdgeSet(entities, distance, isTangentChain)` (§8.3):
    /// gate first, then the input-side checks; returns `true` (§8.3).
    pub fn add_equal_distance_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        distance: &ValueInput,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::EqualDistance);
        input.set_entities(entities);
        input.set_distance(Some(distance.clone()))?;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// `addTwoDistancesChamferEdgeSet(entities, distanceOne, distanceTwo,
    /// isFlipped, isTangentChain)` (§8.3, m-z §16.1).
    pub fn add_two_distances_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        distance_one: &ValueInput,
        distance_two: &ValueInput,
        is_flipped: bool,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::TwoDistances);
        input.set_entities(entities);
        input.set_distance_one(Some(distance_one.clone()))?;
        input.set_distance_two(Some(distance_two.clone()))?;
        input.is_flipped = is_flipped;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// `addDistanceAndAngleChamferEdgeSet(entities, distance, angle, isFlipped,
    /// isTangentChain)` (§8.3).
    pub fn add_distance_and_angle_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        distance: &ValueInput,
        angle: &ValueInput,
        is_flipped: bool,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = ChamferEdgeSetInput::new(ChamferEdgeSetKind::DistanceAndAngle);
        input.set_entities(entities);
        input.set_distance(Some(distance.clone()))?;
        input.set_angle(Some(angle.clone()))?;
        input.is_flipped = is_flipped;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// The common path of the three adds: the gate has run, the input is checked;
    /// this builds the set with its §24.6 parameters and pushes it onto the state.
    fn push_built_set(
        comp: &mut Component,
        feature: FeatureId,
        input: ChamferEdgeSetInput,
    ) -> Result<bool, FeatureError> {
        let set = build_chamfer_edge_set(comp, feature, &input)?;
        {
            let Some(state) = comp.chamfer_state_mut(feature) else {
                return Err(FeatureError::InternalValidation("no chamfer state"));
            };
            state.edge_sets.push(set);
        }
        mark_recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// ChamferEdgeSet mutators (§8.4): gated associated functions
// ---------------------------------------------------------------------------

impl ChamferEdgeSet {
    /// §8.4 `deleteMe` **[RB]**: removes the set at `index` from the chamfer and
    /// frees its parameters with it; the surviving sets keep theirs.
    ///
    /// The gate runs first (code 3). The edit re-applies the surviving sets, so
    /// deleting the only set fails with code 2 before anything runs: the set, its
    /// parameters and the health stay.
    pub fn delete_me(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if index >= state.edge_sets.len() {
            return Err(FeatureError::BadIndex);
        }
        if state.edge_sets.len() == 1 {
            return Err(FeatureError::InternalValidation(
                "a chamfer needs at least one edge set",
            ));
        }
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let set = state.edge_sets.remove(index);
        free_params(comp, feature, &set.all_param_ids());
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// §8.4 `edges` (set **[RB]**).
    pub fn set_edges(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        entities: Vec<BlendEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.entities = entities;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §8.4 `isTangentChain` (set **[RB]**).
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.apply_is_tangent_chain(value);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §8.4 `isFlipped` (set **[RB on set]**, TwoDistances and DistanceAndAngle
    /// only — the flag exists on every kind's record but only reads meaningfully
    /// on those two).
    pub fn set_is_flipped(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.apply_is_flipped(value);
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// ChamferTypeDefinition (§8.6, RETIRED)
// ---------------------------------------------------------------------------

/// `ChamferTypeDefinition` (§8.6, **RETIRED**): the base type-definition object.
/// The model is minimal — the kind of the single edge set the definition describes,
/// the parent feature and the parameter ids the API exposes as `ModelParameter`s
/// (the fillet precedent exposes the ids). `TwoDistancesChamferTypeDefinition` is
/// retired (m-z §16.2) and exposes no value getters, so the two-distances kinds
/// carry no ids here.
#[derive(Clone, Debug)]
pub struct ChamferTypeDefinition {
    kind: ChamferEdgeSetKind,
    parent: FeatureId,
    distance_param: Option<ParamId>,
    angle_param: Option<ParamId>,
}

impl ChamferTypeDefinition {
    /// The kind of the single edge set this definition describes. The retired
    /// definition carries it internally (the §8.6 subclasses are the typed views);
    /// the settled surface exposes no kind getter. Nothing in the lib build calls
    /// it — the tests pin the shape (the primitives.rs precedent) — so it carries
    /// the dead-code allowance rather than being deleted.
    #[allow(dead_code)]
    #[must_use]
    pub(crate) const fn kind(&self) -> ChamferEdgeSetKind {
        self.kind
    }

    /// `parentFeature` (§8.6).
    #[must_use]
    pub const fn parent_feature(&self) -> FeatureId {
        self.parent
    }

    /// `distance -> ModelParameter` (EqualDistanceChamferTypeDefinition and
    /// DistanceAndAngleChamferTypeDefinition, §8.6).
    #[must_use]
    pub const fn distance(&self) -> Option<ParamId> {
        self.distance_param
    }

    /// `angle -> ModelParameter` (DistanceAndAngleChamferTypeDefinition, §8.6).
    #[must_use]
    pub const fn angle(&self) -> Option<ParamId> {
        self.angle_param
    }
}

// ---------------------------------------------------------------------------
// ChamferFeature (§8.5): the typed handle
// ---------------------------------------------------------------------------

/// `ChamferFeature` (§8.5): the typed view of one live chamfer feature. Getters
/// return `None` when the feature has no parametric chamfer state (a direct
/// design, the §6.3 state pattern); mutators are associated functions taking
/// `&mut Component` (the hole pattern), each running the roll-back gate first where
/// §8.5 marks it **[RB]**. Of the getters, the retired `edges` read and the edge
/// set's own `edges` read are gated; the type reads and the chain flag are not.
#[derive(Clone, Copy, Debug)]
pub struct ChamferFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ChamferFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The stored chamfer state, when the feature is a live chamfer of a
    /// parametric design.
    #[must_use]
    pub fn state(&self) -> Option<&'a ChamferState> {
        self.comp
            .chamfer_state(self.feature)
            .filter(|state| state.parametric)
    }

    /// §8.5 `edgeSets` (§8.3).
    #[must_use]
    pub fn edge_sets(&self) -> Option<ChamferEdgeSets<'a>> {
        self.state()?;
        Some(ChamferEdgeSets::new(self.comp, self.feature))
    }

    /// §8.5 `cornerType` (get).
    #[must_use]
    pub fn corner_type(&self) -> Option<ChamferCornerTypes> {
        self.state().map(|s| s.corner_type())
    }

    /// §8.5 `cornerType` (set **[RB]**, §1.6): see
    /// [`set_corner_type_raw`](Self::set_corner_type_raw).
    pub fn set_corner_type(
        comp: &mut Component,
        feature: FeatureId,
        value: ChamferCornerTypes,
    ) -> Result<bool, FeatureError> {
        Self::set_corner_type_raw(comp, feature, value.api_value())
    }

    /// §8.5 `cornerType` (set **[RB]**) with a raw integer. A chamfer of a
    /// direct design returns `false` without an error; then the gate runs
    /// (code 3); then the chamfer takes the corner the value maps to (1 miter,
    /// 2 blend, anything else the plain chamfer corner — no value is rejected)
    /// and the call returns `true`.
    pub fn set_corner_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<bool, FeatureError> {
        if !comp.chamfer_state(feature).is_some_and(|s| s.parametric) {
            return Ok(false);
        }
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.chamfer_state_mut(feature) {
            state.corner_type = ChamferCornerTypes::from_applied_value(value);
        }
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// §8.5 retired `isTangentChain` (get, not gated): the stored legacy flag
    /// (U-CH2: true after `createInput2`; U-CH1: a mixed-set chamfer reads true).
    /// A chamfer of a direct design reads `false`.
    pub fn is_tangent_chain(&self) -> Result<bool, FeatureError> {
        let Some(state) = self.comp.chamfer_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        Ok(state.parametric && state.is_tangent_chain())
    }

    /// §8.5 retired `isTangentChain` (set **[RB]**). U-CH1 E: setting chain true on
    /// a mixed-set chamfer returned true.
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.is_tangent_chain = value;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §8.5 retired `edges` (get, gated on parametric chamfers): a chamfer of a
    /// direct design reads null with no error; otherwise the gate runs (code 3
    /// unless rolled back to the chamfer) and the read returns the first edge
    /// set's entities, whatever the number of sets.
    pub fn edges(&self) -> Result<Option<&'a [BlendEntity]>, FeatureError> {
        let Some(state) = self.state() else {
            return Ok(None);
        };
        self.comp.rollback_state(self.feature).check()?;
        Ok(state.edge_sets.first().map(ChamferEdgeSet::entities))
    }

    /// §8.5 retired `edges` (set **[RB]**): the gate runs first (code 3); a
    /// chamfer with more than one set cannot be turned back into a single-type
    /// chamfer (code 2); a single-set chamfer's set takes the new entities.
    pub fn set_edges(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.edge_sets.len() > 1 {
            // U-CH1 E (settled): code 2 on a mixed-set chamfer.
            return Err(FeatureError::InternalValidation(
                "the chamfer has mixed edge sets",
            ));
        }
        let Some(state) = comp.chamfer_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        match state.edge_sets.first_mut() {
            Some(set) => set.entities = entities,
            // A chamfer always has at least one set (add and deleteMe keep one).
            None => {
                return Err(FeatureError::InternalValidation(
                    "the chamfer has no edge sets",
                ));
            }
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §8.5 retired `chamferType` (get, not gated): the kind of the edge set.
    /// A chamfer with more than one set fails with code 2 (even when every set
    /// has the same kind). A chamfer of a direct design reports its first set's
    /// kind with no such check. A chamfer without sets fails with code 2.
    pub fn chamfer_type(&self) -> Result<ChamferTypes, FeatureError> {
        let Some(state) = self.comp.chamfer_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(first) = state.edge_sets.first() else {
            return Err(FeatureError::InternalValidation(
                "the chamfer has no edge sets",
            ));
        };
        if state.parametric && state.edge_sets.len() > 1 {
            return Err(FeatureError::InternalValidation(
                "the chamfer has mixed edge sets",
            ));
        }
        Ok(first.kind().chamfer_type())
    }

    /// §8.5 retired `chamferTypeDefinition` (get; null for non-parametric, §8.5).
    /// A mixed-set chamfer fails code 2 (U-CH1 B, settled). The definition
    /// describes the single set's kind (§8.6, RETIRED).
    pub fn chamfer_type_definition(&self) -> Result<Option<ChamferTypeDefinition>, FeatureError> {
        let Some(state) = self.state() else {
            // §8.5: null for non-parametric.
            return Ok(None);
        };
        let Some(set) = state.edge_sets.first() else {
            return Ok(None);
        };
        if state.edge_sets.len() > 1 {
            // U-CH1 B (settled): code 2 on a mixed-set chamfer.
            return Err(FeatureError::InternalValidation(
                "the chamfer has mixed edge sets",
            ));
        }
        Ok(Some(ChamferTypeDefinition {
            kind: set.kind(),
            parent: self.feature,
            distance_param: set.distance_param(),
            angle_param: set.angle_param(),
        }))
    }

    /// §8.5 retired `setEqualDistance(distance)` **[RB]**. The checks run in this
    /// order: a null distance (code 3); a chamfer of a direct design returns
    /// `false` without an error; the gate (code 3); a chamfer with more than one
    /// set, or none, cannot be turned into a single-type chamfer (code 2).
    ///
    /// There is no type check: the one set becomes an equal-distance set and
    /// reuses its record. Its first parameter keeps its id and name, takes the
    /// role `Distance` and the new value; the second parameter (`Distance 2` or
    /// `Rotate Angle`) is freed, its name burned. The entities and the chain flag
    /// are kept; the corner resets to the plain chamfer corner and the flip flag
    /// to false.
    pub fn set_equal_distance(
        comp: &mut Component,
        feature: FeatureId,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        if !comp.chamfer_state(feature).is_some_and(|s| s.parametric) {
            return Ok(false);
        }
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.edge_sets.len() != 1 {
            return Err(FeatureError::InternalValidation(
                "the chamfer cannot be turned into a single-type chamfer",
            ));
        }
        let set = state.edge_sets[0].clone();
        let first = set.distance_param.or(set.distance_one_param);
        let second: Vec<ParamId> = [set.distance_two_param, set.angle_param]
            .into_iter()
            .flatten()
            .collect();
        free_params(comp, feature, &second);
        if let Some(pid) = first {
            if let Some(param) = comp.param_mut(pid) {
                param.set_role("Distance");
            }
            comp.write_value(pid, &distance);
        }
        if let Some(state) = comp.chamfer_state_mut(feature) {
            let stored = &mut state.edge_sets[0];
            stored.kind = ChamferEdgeSetKind::EqualDistance;
            stored.distance_param = first;
            stored.distance_one_param = None;
            stored.distance_two_param = None;
            stored.angle_param = None;
            stored.is_flipped = false;
            state.corner_type = ChamferCornerTypes::ChamferCornerType;
        }
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// §8.5 retired `setTwoDistances(distanceOne, distanceTwo)` **[RB]**: null
    /// distances fail code 3 (§24.7), then the gate runs (code 3); a chamfer of
    /// another type, or with more than one set, fails code 3; a chamfer without
    /// edge sets fails code 2. On success the set's `Distance 1` / `Distance 2`
    /// are overwritten in place, the corner resets to the plain chamfer corner
    /// and the flip flag to false.
    pub fn set_two_distances(
        comp: &mut Component,
        feature: FeatureId,
        distance_one: Option<ValueInput>,
        distance_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let (Some(distance_one), Some(distance_two)) = (distance_one, distance_two) else {
            return Err(FeatureError::NullArgument("distance"));
        };
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        match state.edge_sets.len() {
            0 => {
                return Err(FeatureError::InternalValidation(
                    "the chamfer has no edge sets",
                ));
            }
            1 => {
                if state.edge_sets[0].kind() != ChamferEdgeSetKind::TwoDistances {
                    // §24.7 (settled): a chamfer of another type fails.
                    return Err(FeatureError::InvalidArgument(
                        "the chamfer is of another type",
                    ));
                }
            }
            _ => {
                // U-CH1 E (settled): code 3 on a mixed-set chamfer.
                return Err(FeatureError::InvalidArgument(
                    "the chamfer has mixed edge sets",
                ));
            }
        }
        let (Some(one), Some(two)) = (
            state.edge_sets[0].distance_one_param(),
            state.edge_sets[0].distance_two_param(),
        ) else {
            return Err(FeatureError::InternalValidation(
                "the two-distances set has no parameters",
            ));
        };
        comp.write_value(one, &distance_one);
        comp.write_value(two, &distance_two);
        reset_corner_and_flip(comp, feature);
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// §8.5 retired `setDistanceAndAngle(distance, angle)` **[RB]**: a null
    /// distance or angle fails code 3 (§24.7), then the gate runs (code 3); a
    /// chamfer of another type, or with more than one set, fails code 3; a
    /// chamfer without edge sets fails code 2. On success the set's `Distance` /
    /// `Rotate Angle` are overwritten in place, the corner resets to the plain
    /// chamfer corner and the flip flag to false.
    pub fn set_distance_and_angle(
        comp: &mut Component,
        feature: FeatureId,
        distance: Option<ValueInput>,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let (Some(distance), Some(angle)) = (distance, angle) else {
            return Err(FeatureError::NullArgument("distance"));
        };
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.chamfer_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        match state.edge_sets.len() {
            0 => {
                return Err(FeatureError::InternalValidation(
                    "the chamfer has no edge sets",
                ));
            }
            1 => {
                if state.edge_sets[0].kind() != ChamferEdgeSetKind::DistanceAndAngle {
                    // §24.7 (settled): a chamfer of another type fails.
                    return Err(FeatureError::InvalidArgument(
                        "the chamfer is of another type",
                    ));
                }
            }
            _ => {
                // U-CH1 E (settled): code 3 on a mixed-set chamfer.
                return Err(FeatureError::InvalidArgument(
                    "the chamfer has mixed edge sets",
                ));
            }
        }
        let (Some(dist), Some(ang)) = (
            state.edge_sets[0].distance_param(),
            state.edge_sets[0].angle_param(),
        ) else {
            return Err(FeatureError::InternalValidation(
                "the distance-and-angle set has no parameters",
            ));
        };
        comp.write_value(dist, &distance);
        comp.write_value(ang, &angle);
        reset_corner_and_flip(comp, feature);
        mark_recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// ChamferFeatures (§8.1): the typed collection
// ---------------------------------------------------------------------------

/// `ChamferFeatures` (§8.1): the typed collection of chamfer features. Creation
/// order enumeration (U-GEN1). The retired `createInput(edges, isTangentChain)`
/// factory stores its arguments (§8.2, U-CH2); `createInput2()` returns an empty
/// input keeping `isTangentChain` true. Creation is through [`add`] taking
/// `&mut Component` (the hole pattern).
#[derive(Clone, Copy, Debug)]
pub struct ChamferFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ChamferFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The chamfer features in creation order (§8.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Chamfer)
            .map(Feature::id)
            .collect()
    }

    /// `item(i)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<ChamferFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(ChamferFeature::new(self.comp, id))
    }

    /// `count`: the live chamfer features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ChamferFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ChamferFeature::new(self.comp, id))
    }

    /// §8.1 `createInput(edges, isTangentChain)`: the **RETIRED** factory. It
    /// stores its arguments (§8.2, U-CH2: the constructor zeroes `cornerType`, the
    /// factory then stores its `isTangentChain` argument); add sets through
    /// [`ChamferFeatureInput::chamfer_edge_sets`].
    pub fn create_input(entities: Vec<BlendEntity>, is_tangent_chain: bool) -> ChamferFeatureInput {
        let mut input = ChamferFeatureInput::new();
        input.set_edges(entities);
        input.set_is_tangent_chain(is_tangent_chain);
        input
    }

    /// §8.1 `createInput2()`: the current factory. An empty input; `isTangentChain`
    /// stays true (U-CH2). Add sets through
    /// [`ChamferFeatureInput::chamfer_edge_sets`].
    pub fn create_input2() -> ChamferFeatureInput {
        ChamferFeatureInput::new()
    }

    /// §8.1 `add(input)`: creates the chamfer (see [`add_chamfer`] for the
    /// checks). Failed calls are recorded into the last-error sink (§24) before
    /// they are returned.
    pub fn add(
        comp: &mut Component,
        input: &ChamferFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_chamfer(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§8.1, §24.7)
// ---------------------------------------------------------------------------

/// `ChamferFeatures::add(input)` (§8.1): creates the chamfer. The failed calls are
/// recorded into the last-error sink (§24) before they are returned.
pub fn add_chamfer(
    comp: &mut Component,
    input: &ChamferFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_chamfer(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation path (§8.1, §24.7). The checks run in this order:
///
/// 1. the target base feature, when one is set (§1.4);
/// 2. the sets: without the retired input `edges`, the input's edge sets in
///    order, and none at all fails with code 2. With the retired `edges` the edge
///    sets are ignored and one set is built from those edges and the retired
///    `setTo*` setting (an equal distance uses its one value; no flip; the input's
///    chain flag); retired edges without a setting fail with code 2;
/// 3. every set carries the values its kind needs (code 2).
///
/// A failure creates no feature and no parameter. The corner type is applied on
/// both paths. The chamfer class creates no class-level parameters (§24.6: the
/// roles belong to the edge sets).
fn create_chamfer(
    comp: &mut Component,
    input: &ChamferFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature() {
        comp.check_target_base_feature(target)?;
    }
    let set_inputs: Vec<ChamferEdgeSetInput> = match &input.edges {
        Some(edges) => {
            let Some(setting) = input.legacy_setting() else {
                return Err(FeatureError::InternalValidation(
                    "the retired chamfer edges need a chamfer type",
                ));
            };
            vec![legacy_edge_set(edges, setting, input.is_tangent_chain())]
        }
        None => input.chamfer_edge_sets().as_slice().to_vec(),
    };
    if set_inputs.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the chamfer input has no edge sets",
        ));
    }
    for set_input in &set_inputs {
        check_chamfer_edge_set(set_input)?;
    }
    let id = comp.add_feature_with_roles(FeatureClass::Chamfer, &[]);
    let mut edge_sets = Vec::new();
    for set_input in &set_inputs {
        edge_sets.push(build_chamfer_edge_set(comp, id, set_input)?);
    }
    let mut state = ChamferState::new(input.corner_type(), input.is_tangent_chain());
    state.edge_sets = edge_sets;
    state.parametric = comp.is_parametric_component();
    comp.set_chamfer_state(id, state);
    Ok(id)
}

/// The one set the retired input members describe: the retired edges, the kind
/// and values of the `setTo*` setting, no flip and the input's chain flag.
fn legacy_edge_set(
    edges: &[BlendEntity],
    setting: &LegacyChamferSetting,
    is_tangent_chain: bool,
) -> ChamferEdgeSetInput {
    let mut set = match setting {
        LegacyChamferSetting::EqualDistance(distance) => {
            let mut set = ChamferEdgeSetInput::new(ChamferEdgeSetKind::EqualDistance);
            set.distance = Some(distance.clone());
            set
        }
        LegacyChamferSetting::TwoDistances(one, two) => {
            let mut set = ChamferEdgeSetInput::new(ChamferEdgeSetKind::TwoDistances);
            set.distance_one = Some(one.clone());
            set.distance_two = Some(two.clone());
            set
        }
        LegacyChamferSetting::DistanceAndAngle(distance, angle) => {
            let mut set = ChamferEdgeSetInput::new(ChamferEdgeSetKind::DistanceAndAngle);
            set.distance = Some(distance.clone());
            set.angle = Some(angle.clone());
            set
        }
    };
    set.entities = edges.to_vec();
    set.is_tangent_chain = is_tangent_chain;
    set.is_flipped = false;
    set
}

// ---------------------------------------------------------------------------
// Unit tests (settled behaviour)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extent::ValueInput;
    use cw_topology::EdgeId;

    fn entity(i: u32) -> BlendEntity {
        BlendEntity::Edge(EdgeId::new(i))
    }

    /// U-CH2: `createInput2` keeps `isTangentChain` true and the cornerType default;
    /// the retired `createInput` stores its argument.
    #[test]
    fn input_defaults_and_retired_factory() {
        let input = ChamferFeatures::create_input2();
        assert_eq!(input.corner_type(), ChamferCornerTypes::ChamferCornerType);
        assert!(input.is_tangent_chain());
        assert_eq!(input.chamfer_edge_sets().count(), 0);

        let retired = ChamferFeatures::create_input(vec![entity(0)], false);
        assert!(!retired.is_tangent_chain());
        assert_eq!(retired.corner_type(), ChamferCornerTypes::ChamferCornerType);
        assert_eq!(retired.edges().unwrap(), &[entity(0)][..]);
    }

    /// The retired input `edges` getter reports code 2 if unset (§8.2).
    #[test]
    fn input_edges_getter_reports_two_when_unset() {
        let input = ChamferFeatures::create_input2();
        let err = input.edges().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    use crate::error::FeatureErrorCode;

    /// The add path builds the settled state: cornerType default, chain true, one
    /// equal-distance set with its `Distance` parameter holding the settled value.
    #[test]
    fn add_builds_equal_distance_set() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        let state = comp.chamfer_state(id).expect("the state is stored");
        assert_eq!(state.corner_type(), ChamferCornerTypes::ChamferCornerType);
        assert!(state.is_tangent_chain());
        assert_eq!(state.edge_sets().len(), 1);
        let set = &state.edge_sets()[0];
        assert_eq!(set.kind(), ChamferEdgeSetKind::EqualDistance);
        let pid = set.distance_param().expect("the Distance parameter");
        let param = comp.param(pid).expect("the parameter is live");
        assert_eq!(param.role(), "Distance");
        assert_eq!(param.expression(), "1.00 cm");
        assert_eq!(comp.params().len(), 1);
    }

    /// The two-distances and distance-and-angle sets allocate the §24.6 parameters
    /// with the settled expressions.
    #[test]
    fn add_builds_two_distances_and_angle_sets() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_two_distances_edge_set(
            vec![entity(0)],
            ValueInput::Real(0.1),
            ValueInput::Real(0.3),
            false,
            true,
        );
        input
            .chamfer_edge_sets_mut()
            .add_distance_and_angle_edge_set(
                vec![entity(1)],
                ValueInput::Real(0.2),
                ValueInput::Real(0.6),
                true,
                true,
            );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        let state = comp.chamfer_state(id).unwrap();
        assert_eq!(state.edge_sets().len(), 2);
        assert_eq!(comp.params().len(), 4); // 2 + 2 parameters

        let two = &state.edge_sets()[0];
        assert_eq!(two.kind(), ChamferEdgeSetKind::TwoDistances);
        let one = comp.param(two.distance_one_param().unwrap()).unwrap();
        assert_eq!(one.role(), "Distance 1");
        assert_eq!(one.expression(), "0.10 cm");
        let two_param = comp.param(two.distance_two_param().unwrap()).unwrap();
        assert_eq!(two_param.role(), "Distance 2");
        assert_eq!(two_param.expression(), "0.30 cm");

        let angle = &state.edge_sets()[1];
        assert_eq!(angle.kind(), ChamferEdgeSetKind::DistanceAndAngle);
        assert!(angle.is_flipped());
        let dist = comp.param(angle.distance_param().unwrap()).unwrap();
        assert_eq!(dist.role(), "Distance");
        let ang = comp.param(angle.angle_param().unwrap()).unwrap();
        assert_eq!(ang.role(), "Rotate Angle");
        assert_eq!(ang.expression(), "34.4 deg");
    }

    /// The feature-side adds are gated (§8.3 **[RB]**): before the roll-back the
    /// add fails code 3; after `roll_to` it returns true and the set appears.
    #[test]
    fn feature_side_adds_are_gated() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();

        let err = ChamferEdgeSets::add_equal_distance_edge_set(
            &mut comp,
            id,
            vec![],
            &ValueInput::Real(2.0),
            true,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edge_sets()
                .unwrap()
                .count(),
            1
        );
        comp.roll_to(id).unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edge_sets()
                .unwrap()
                .count(),
            1
        );
        let added = ChamferEdgeSets::add_equal_distance_edge_set(
            &mut comp,
            id,
            vec![entity(1)],
            &ValueInput::Real(2.0),
            true,
        )
        .unwrap();
        assert!(added);
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edge_sets()
                .unwrap()
                .count(),
            2
        );
    }

    /// `item` semantics (§1.2): out of range → code 3. A deleted feature's edge-set
    /// member reports no state; the associated mutator on the dead slot fails code 2.
    #[test]
    fn edge_set_item_errors() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        let feature = ChamferFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.edge_sets().unwrap().item(5).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        comp.delete_me(id).unwrap();
        // The handle outlives the feature record: its edge-set member reports no
        // state. The gated mutator on the dead slot fails at the gate first (§1.6:
        // a feature with no timeline object is rejected without roll-back, code 3).
        let dead = ChamferFeature::new(&comp, id);
        assert!(dead.edge_sets().is_none());
        assert_eq!(
            ChamferEdgeSet::delete_me(&mut comp, id, 0)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    /// `deleteMe` frees the set's parameters with it (names stay burned, U-GEN4);
    /// the last set cannot be deleted.
    #[test]
    fn delete_me_frees_params() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        input.chamfer_edge_sets_mut().add_two_distances_edge_set(
            vec![entity(1)],
            ValueInput::Real(0.1),
            ValueInput::Real(0.3),
            false,
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        assert_eq!(comp.params().len(), 3);
        assert!(ChamferEdgeSet::delete_me(&mut comp, id, 0).unwrap());
        assert_eq!(comp.params().len(), 2); // the Distance parameter is freed
        let state = comp.chamfer_state(id).unwrap();
        assert_eq!(state.edge_sets().len(), 1);
        assert_eq!(
            state.edge_sets()[0].kind(),
            ChamferEdgeSetKind::TwoDistances
        );
        let err = ChamferEdgeSet::delete_me(&mut comp, id, 0).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(comp.params().len(), 2);
        // The feature delete frees the rest with it.
        assert!(comp.delete_me(id).unwrap());
        assert_eq!(comp.params().len(), 0);
    }

    /// `cornerType` round-trip (settled setter, §8.5 **[RB]**).
    #[test]
    fn corner_type_roundtrip() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        let feature = ChamferFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.corner_type(),
            Some(ChamferCornerTypes::ChamferCornerType)
        );
        let err =
            ChamferFeature::set_corner_type(&mut comp, id, ChamferCornerTypes::MiterCornerType)
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError); // the gate
        comp.roll_to(id).unwrap();
        ChamferFeature::set_corner_type(&mut comp, id, ChamferCornerTypes::MiterCornerType)
            .unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp).item(0).unwrap().corner_type(),
            Some(ChamferCornerTypes::MiterCornerType)
        );
    }

    /// The retired setters' settled failures (§24.7, U-CH1): null → code 3; a
    /// chamfer of another type → code 3 for `setTwoDistances`/`setDistanceAndAngle`;
    /// mixed sets → code 2 for `setEqualDistance` and code 3 for the other two.
    #[test]
    fn retired_setter_failures() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // Null fails code 3 (§24.7).
        assert_eq!(
            ChamferFeature::set_two_distances(&mut comp, id, None, Some(ValueInput::Real(0.3)))
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        // Another type fails code 3 (§24.7).
        assert_eq!(
            ChamferFeature::set_two_distances(
                &mut comp,
                id,
                Some(ValueInput::Real(0.1)),
                Some(ValueInput::Real(0.3))
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            ChamferFeature::set_distance_and_angle(
                &mut comp,
                id,
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(0.6))
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        // setEqualDistance has no type check: it rewrites the one set.
        assert!(
            ChamferFeature::set_equal_distance(&mut comp, id, Some(ValueInput::Real(1.5))).unwrap()
        );
        let state = comp.chamfer_state(id).unwrap();
        assert_eq!(state.edge_sets().len(), 1);
        assert_eq!(
            state.edge_sets()[0].kind(),
            ChamferEdgeSetKind::EqualDistance
        );
        assert_eq!(
            comp.param(state.edge_sets()[0].distance_param().unwrap())
                .unwrap()
                .expression(),
            "1.50 cm"
        );
    }

    /// U-CH1 (settled): on a mixed-set chamfer `setEqualDistance` failed code 2 and
    /// `setTwoDistances`/`setDistanceAndAngle` failed code 3; both sets stayed
    /// healthy.
    #[test]
    fn retired_setters_on_mixed_sets() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        input.chamfer_edge_sets_mut().add_two_distances_edge_set(
            vec![entity(1)],
            ValueInput::Real(0.1),
            ValueInput::Real(0.3),
            false,
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        assert_eq!(
            ChamferFeature::set_equal_distance(&mut comp, id, Some(ValueInput::Real(2.0)))
                .unwrap_err()
                .code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            ChamferFeature::set_two_distances(
                &mut comp,
                id,
                Some(ValueInput::Real(0.1)),
                Some(ValueInput::Real(0.3))
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            ChamferFeature::set_distance_and_angle(
                &mut comp,
                id,
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(0.6))
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        // Both sets stayed healthy (U-CH1).
        assert_eq!(comp.chamfer_state(id).unwrap().edge_sets().len(), 2);
    }

    /// The retired `edges` member (§8.5): the getter is gated and reads the first
    /// set's entities; a mixed-set chamfer's setter fails code 2 (U-CH1 E).
    #[test]
    fn retired_edges_member() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edges()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        comp.roll_to(id).unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edges()
                .unwrap(),
            Some(&[entity(0)][..])
        );
        ChamferEdgeSet::set_edges(&mut comp, id, 0, vec![entity(7)]).unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(0)
                .unwrap()
                .edges()
                .unwrap(),
            Some(&[entity(7)][..])
        );

        // The mixed-set setter fails code 2 (U-CH1 E).
        let mut input2 = ChamferFeatures::create_input2();
        input2.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(2)],
            ValueInput::Real(1.0),
            true,
        );
        input2.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(3)],
            ValueInput::Real(1.0),
            true,
        );
        let id2 = ChamferFeatures::add(&mut comp, &input2).unwrap();
        comp.roll_to(id2).unwrap();
        assert_eq!(
            ChamferFeature::set_edges(&mut comp, id2, vec![entity(9)])
                .unwrap_err()
                .code(),
            FeatureErrorCode::InternalValidationError
        );
        // The rolled-back mixed-set getter reads the first set's entities.
        assert_eq!(
            ChamferFeatures::new(&comp)
                .item(1)
                .unwrap()
                .edges()
                .unwrap(),
            Some(&[entity(2)][..])
        );
    }

    /// The retired type reads (§8.5): a single-set chamfer reports its kind's
    /// discriminant; mixed sets fail code 2 (U-CH1 B); a chamfer of a direct
    /// design reports null for the definition and the first set's kind for the
    /// type.
    #[test]
    fn retired_type_reads() {
        let mut comp = Component::new();
        let mut input = ChamferFeatures::create_input2();
        input.chamfer_edge_sets_mut().add_two_distances_edge_set(
            vec![entity(0)],
            ValueInput::Real(0.1),
            ValueInput::Real(0.3),
            false,
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        let feature = ChamferFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.chamfer_type().unwrap(),
            ChamferTypes::TwoDistancesChamferType
        );
        let definition = feature.chamfer_type_definition().unwrap().unwrap();
        assert_eq!(definition.parent_feature(), id);
        // The retired two-distances definition exposes no value getters (m-z §16.2).
        assert_eq!(definition.kind(), ChamferEdgeSetKind::TwoDistances);
        assert!(definition.distance().is_none());
        assert!(definition.angle().is_none());

        // Mixed sets fail code 2 (U-CH1 B).
        let mut input2 = ChamferFeatures::create_input2();
        input2.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(1)],
            ValueInput::Real(1.0),
            true,
        );
        input2.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(2)],
            ValueInput::Real(1.0),
            true,
        );
        let id2 = ChamferFeatures::add(&mut comp, &input2).unwrap();
        let feature2 = ChamferFeature::new(&comp, id2);
        assert_eq!(
            feature2.chamfer_type().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            feature2.chamfer_type_definition().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );

        // A direct (non-parametric) chamfer exposes no parametric state.
        let mut direct = Component::new_direct();
        let mut input3 = ChamferFeatures::create_input2();
        input3.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id3 = ChamferFeatures::add(&mut direct, &input3).unwrap();
        assert!(!direct.chamfer_state(id3).unwrap().is_parametric());
        let feature3 = ChamferFeatures::new(&direct).item(0).unwrap();
        assert!(feature3.state().is_none());
        assert_eq!(feature3.edges().unwrap(), None); // §8.5: null for non-parametric
        assert!(feature3.chamfer_type_definition().unwrap().is_none());
        assert_eq!(
            feature3.chamfer_type().unwrap(),
            ChamferTypes::EqualDistanceChamferType
        );
    }

    /// The retired input `setTo*` methods store the single-type setting (§8.2) and
    /// null-check (§24.7); without the retired edges the edge sets win.
    #[test]
    fn legacy_input_setting_is_stored_and_ignored() {
        let mut input = ChamferFeatures::create_input2();
        assert!(input.legacy_setting().is_none());
        assert_eq!(
            input
                .set_to_two_distances(None, Some(ValueInput::Real(0.3)))
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        input
            .set_to_distance_and_angle(Some(ValueInput::Real(0.2)), Some(ValueInput::Real(0.6)))
            .unwrap();
        assert!(matches!(
            input.legacy_setting(),
            Some(LegacyChamferSetting::DistanceAndAngle(_, _))
        ));
        let mut comp = Component::new();
        input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
            vec![entity(0)],
            ValueInput::Real(1.0),
            true,
        );
        let id = ChamferFeatures::add(&mut comp, &input).unwrap();
        // The stored state carries the edge set only; the legacy setting left no
        // trace.
        let state = comp.chamfer_state(id).unwrap();
        assert_eq!(state.edge_sets().len(), 1);
        assert_eq!(comp.params().len(), 1);
    }

    /// An input without edge sets fails with code 2 and creates nothing.
    #[test]
    fn add_without_edge_sets_fails_with_code_2() {
        let mut comp = Component::new();
        let input = ChamferFeatures::create_input2();
        let err = ChamferFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(ChamferFeatures::new(&comp).count(), 0);
        assert_eq!(comp.params().len(), 0);
    }
}
