//! The fillet family (§7, m-z §9.6 rule fillet, §16.3–16.4 variable radius).
//!
//! The model covers the settled API surface:
//!
//! - [`FilletFeatureTypes`]: the three fillet kinds (constant/chord/asymmetric/
//!   variable-radius edge sets, full round, rule);
//! - [`FilletFeatureInput`] / [`FullRoundFilletFeatureInput`] /
//!   [`RuleFilletFeatureInput`]: the input objects and their sub-collections
//!   ([`FilletEdgeSetInputs`], [`FullRoundFilletFaceSets`]);
//! - [`FilletEdgeSetInput`] and its four kinds (§7.3–7.4): the settled continuity
//!   setter (accepts exactly Tangent/Curvature), the tangency-weight setter (rejects
//!   only null), the variable-radius `setMidRadii` sorted insert (the off-by-one of
//!   the reference's insert, m-z §16.4) and the string-position code-100 comparison;
//! - [`FilletState`]: the per-feature stored state (edge sets with their §24.6
//!   parameters, full-round face sets, rule settings);
//! - [`FilletFeature`] / [`FilletFeatures`]: the typed handle and collection.
//!
//! The fillet compute ([`Component::compute_fillet`]) removes the blend from the
//! registered body that owns the blended edges; see
//! [`crate::compute::compute_blend`] for the shapes it settles and the health keys
//! it reports.

use cw_expr::{NoVariables, evaluate_expression};
use cw_topology::{EdgeId, FaceId};
use cw_units::{UnitContext, UnitSystem};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ParamId;

// ---------------------------------------------------------------------------
// Enums (§2)
// ---------------------------------------------------------------------------

/// `FilletFeatureTypes` (§2): the fillet kind. `filletFeatureType` on the feature
/// reports it; `FilletFeatures` enumeration includes all three (§7.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum FilletFeatureTypes {
    /// A constant/chord/asymmetric/variable-radius edge fillet (type 0).
    #[default]
    FilletFeatureType = 0,
    /// A rule fillet (type 1).
    RuleFilletFeatureType = 1,
    /// A full-round fillet (type 2).
    FullRoundFilletFeatureType = 2,
}

impl FilletFeatureTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::FilletFeatureType),
            1 => Some(Self::RuleFilletFeatureType),
            2 => Some(Self::FullRoundFilletFeatureType),
            _ => None,
        }
    }
}

/// `SurfaceContinuityTypes` (§2): the blend continuity of an edge set. The input
/// setter accepts exactly Tangent (1) and Curvature (2) and rejects Connected (0)
/// and everything else with code 3 (§7.4); it does **not** check
/// the edge-set kind (Curvature is stored on an asymmetric input too, U-FI6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum SurfaceContinuityTypes {
    /// Connected (0): rejected by the input continuity setter.
    ConnectedSurfaceContinuityType = 0,
    /// Tangent (1): the default.
    #[default]
    TangentSurfaceContinuityType = 1,
    /// Curvature (2).
    CurvatureSurfaceContinuityType = 2,
}

impl SurfaceContinuityTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ConnectedSurfaceContinuityType),
            1 => Some(Self::TangentSurfaceContinuityType),
            2 => Some(Self::CurvatureSurfaceContinuityType),
            _ => None,
        }
    }
}

/// `RuleFilletRuleTypes` (m-z §9.6): the rule fillet's edge-selection rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum RuleFilletRuleTypes {
    /// AllEdges (0): every edge of the given faces or features is filleted.
    #[default]
    AllEdgesRuleFilletRuleType = 0,
    /// BetweenFacesOrFeatures (1): only edges where set one meets set two.
    BetweenFacesOrFeaturesRuleFilletRuleType = 1,
}

impl RuleFilletRuleTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::AllEdgesRuleFilletRuleType),
            1 => Some(Self::BetweenFacesOrFeaturesRuleFilletRuleType),
            _ => None,
        }
    }
}

/// `RuleFilletTopologyTypes` (m-z §9.6): rounds are convex edges, fillets concave.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum RuleFilletTopologyTypes {
    /// RoundsAndFillets (0): the default (the input constructor zeroes the field).
    #[default]
    RoundsAndFilletsRuleFilletTopologyType = 0,
    /// RoundsOnly (1).
    RoundsOnlyRuleFilletTopologyType = 1,
    /// FilletsOnly (2).
    FilletsOnlyRuleFilletTopologyType = 2,
}

impl RuleFilletTopologyTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; the setter accepts only 0, 1, 2 and
    /// fails with code 3 otherwise (m-z §9.6).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::RoundsAndFilletsRuleFilletTopologyType),
            1 => Some(Self::RoundsOnlyRuleFilletTopologyType),
            2 => Some(Self::FilletsOnlyRuleFilletTopologyType),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Blend entity references (§7.3)
// ---------------------------------------------------------------------------

/// One entity an edge set references (§7.3): a BRep edge, a BRep face (all its
/// edges) or a feature (all edges associated with it). The model mirrors
/// [`GeometryIdentity`](crate::extent::GeometryIdentity); the compute expands a
/// face to its edges through the registered body geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BlendEntity {
    /// A BRep edge, by the topology layer's edge id.
    Edge(EdgeId),
    /// A BRep face, by the topology layer's face id.
    Face(FaceId),
    /// A feature, by its feature id.
    Feature(FeatureId),
}

/// The edge-set kind (§7.3–7.4): the four `add*EdgeSet` builders on
/// `FilletEdgeSetInputs` and on an existing feature (§7.6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum FilletEdgeSetKind {
    /// Constant radius.
    #[default]
    ConstantRadius,
    /// Chord length.
    ChordLength,
    /// Asymmetric radius.
    Asymmetric,
    /// Variable radius (m-z §16.3–16.4).
    VariableRadius,
}

// ---------------------------------------------------------------------------
// FilletEdgeSetInput (§7.3–7.4) and its kinds
// ---------------------------------------------------------------------------

/// The sorted-insert comparison value of a position (`ValueInput`): a real reads as
/// itself; a string raises the code-100 `ClassSpecificError` (m-z §16.4) and
/// reads as its initial `-1.0`, so it orders ahead of
/// every real position.
fn position_order_value(pos: &ValueInput) -> f64 {
    match pos {
        ValueInput::Real(v) => *v,
        ValueInput::Expression(_) => -1.0,
    }
}

/// The sorted-insert helper (m-z §16.4), shared by `setMidRadii`
/// and the feature's `addMidPosition`. The first pair is appended; a later pair is
/// inserted just before the first stored position whose value is not smaller than
/// the new one (a duplicate goes before its equal). **Off-by-one (settled):** when
/// the walk reaches the last stored entry without finding such a position, the pair
/// is still inserted **before that last entry** rather than appended — so
/// `setMidRadii([r1, r2], [0.2, 0.5])` stores the order 0.5, 0.2.
fn sorted_insert_mid(
    positions: &mut Vec<ValueInput>,
    radii: &mut Vec<ValueInput>,
    pos: ValueInput,
    rad: ValueInput,
) -> usize {
    if positions.is_empty() {
        positions.push(pos);
        radii.push(rad);
        return 0;
    }
    // The new position's comparison value; a string records the code-100 error here.
    let new_val = match &pos {
        ValueInput::Real(v) => *v,
        ValueInput::Expression(_) => {
            record_feature_error(&FeatureError::ClassSpecificError(
                "the fillet position is an expression where a plain number is needed",
            ));
            -1.0
        }
    };
    let mut insert_at = positions.len();
    for (i, stored) in positions.iter().enumerate() {
        if position_order_value(stored) >= new_val {
            insert_at = i;
            break;
        }
    }
    // The settled off-by-one: reaching the end inserts before the last entry, not after.
    if insert_at == positions.len() {
        insert_at = positions.len() - 1;
    }
    positions.insert(insert_at, pos);
    radii.insert(insert_at, rad);
    insert_at
}

/// `FilletEdgeSetInput` (§7.4) and its four subclasses (§7.3): the input-side edge
/// set. One struct with a [`FilletEdgeSetKind`] discriminant; the kind-specific
/// getters return `None` for the wrong kind (the API's separate classes are the
/// typed views of this one record).
///
/// Settled setters (§7.4):
/// - `continuity` accepts exactly Tangent (1) and Curvature (2), code 3 otherwise,
///   with **no** kind check (U-FI6);
/// - `tangencyWeight` rejects only a null value (code 3) and stores anything else;
///   the `[0.1, 2.0]` range is checked at `add`, not here (U-FI4).
#[derive(Clone, Debug)]
pub struct FilletEdgeSetInput {
    kind: FilletEdgeSetKind,
    entities: Vec<BlendEntity>,
    continuity: SurfaceContinuityTypes,
    tangency_weight: Option<ValueInput>,
    // The tangent-chain flag passed to the `add*EdgeSet` builders (§7.3); carried
    // onto the feature-side set (§7.7 `isTangentChain`).
    is_tangent_chain: bool,
    // ConstantRadiusFilletEdgeSetInput (§7.4).
    radius: Option<ValueInput>,
    // ChordLengthFilletEdgeSetInput (§7.4).
    chord_length: Option<ValueInput>,
    // AsymmetricFilletEdgeSetInput (§7.4).
    offset_one: Option<ValueInput>,
    offset_two: Option<ValueInput>,
    is_flipped: bool,
    // VariableRadiusFilletEdgeSetInput (m-z §16.4).
    start_radius: Option<ValueInput>,
    end_radius: Option<ValueInput>,
    mid_positions: Vec<ValueInput>,
    mid_radii: Vec<ValueInput>,
}

impl FilletEdgeSetInput {
    /// A fresh input of `kind`: continuity Tangent (the default), tangency weight
    /// 1.0, no flip.
    pub fn new(kind: FilletEdgeSetKind) -> Self {
        Self {
            kind,
            entities: Vec::new(),
            continuity: SurfaceContinuityTypes::default(),
            tangency_weight: Some(ValueInput::Real(1.0)),
            is_tangent_chain: false,
            radius: None,
            chord_length: None,
            offset_one: None,
            offset_two: None,
            is_flipped: false,
            start_radius: None,
            end_radius: None,
            mid_positions: Vec::new(),
            mid_radii: Vec::new(),
        }
    }

    /// The edge-set kind.
    #[must_use]
    pub const fn kind(&self) -> FilletEdgeSetKind {
        self.kind
    }

    /// `entities` (get/set): edges, faces and features (constant radius and chord);
    /// edges only (variable, §7.3).
    #[must_use]
    pub fn entities(&self) -> &[BlendEntity] {
        &self.entities
    }

    pub fn set_entities(&mut self, entities: Vec<BlendEntity>) {
        self.entities = entities;
    }

    /// `continuity` (get): Tangent by default.
    #[must_use]
    pub const fn continuity(&self) -> SurfaceContinuityTypes {
        self.continuity
    }

    /// `continuity` (set, §7.4): accepts exactly Tangent (1) and Curvature (2);
    /// Connected (0) and every other value fail with code 3.
    /// No edge-set-kind check: Curvature is stored on an
    /// asymmetric input too (U-FI6).
    pub fn set_continuity(&mut self, value: SurfaceContinuityTypes) -> Result<(), FeatureError> {
        match value {
            SurfaceContinuityTypes::TangentSurfaceContinuityType
            | SurfaceContinuityTypes::CurvatureSurfaceContinuityType => {
                self.continuity = value;
                Ok(())
            }
            _ => Err(FeatureError::EnumOutOfRange("continuity")),
        }
    }

    /// `tangencyWeight` (get): unitless, default 1.0.
    #[must_use]
    pub const fn tangency_weight(&self) -> Option<&ValueInput> {
        self.tangency_weight.as_ref()
    }

    /// `tangencyWeight` (set, §7.4 U-FI4): rejects only a null value (code 3) and
    /// stores anything else — the `[0.1, 2.0]` range is checked at `add`, not here.
    pub fn set_tangency_weight(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("tangencyWeight"));
        };
        self.tangency_weight = Some(value);
        Ok(())
    }

    /// The tangent-chain flag stored by the `add*EdgeSet` builder (§7.3); the
    /// feature-side set re-exposes it as `isTangentChain` (§7.7).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    pub const fn set_is_tangent_chain(&mut self, value: bool) {
        self.is_tangent_chain = value;
    }

    /// `radius` (get/set, ConstantRadius only).
    #[must_use]
    pub const fn radius(&self) -> Option<&ValueInput> {
        self.radius.as_ref()
    }

    pub fn set_radius(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("radius"));
        };
        self.radius = Some(value);
        Ok(())
    }

    /// `chordLength` (get/set, ChordLength only).
    #[must_use]
    pub const fn chord_length(&self) -> Option<&ValueInput> {
        self.chord_length.as_ref()
    }

    pub fn set_chord_length(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("chordLength"));
        };
        self.chord_length = Some(value);
        Ok(())
    }

    /// `offsetOne` / `offsetTwo` (get, Asymmetric only).
    #[must_use]
    pub const fn offset_one(&self) -> Option<&ValueInput> {
        self.offset_one.as_ref()
    }

    #[must_use]
    pub const fn offset_two(&self) -> Option<&ValueInput> {
        self.offset_two.as_ref()
    }

    /// `setAsymmetricOffsets` (Asymmetric): a real is in cm; a string may carry
    /// units. Null fails with code 3.
    pub fn set_asymmetric_offsets(
        &mut self,
        offset_one: Option<ValueInput>,
        offset_two: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let (Some(o1), Some(o2)) = (offset_one, offset_two) else {
            return Err(FeatureError::NullArgument("offsetOne"));
        };
        self.offset_one = Some(o1);
        self.offset_two = Some(o2);
        Ok(())
    }

    /// `isFlipped` (get/set, Asymmetric): false — offsetOne goes in direction one;
    /// true — the offsets swap directions.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    pub const fn set_is_flipped(&mut self, value: bool) {
        self.is_flipped = value;
    }

    /// `startRadius` / `endRadius` (get/set, VariableRadius only, m-z §16.4).
    #[must_use]
    pub const fn start_radius(&self) -> Option<&ValueInput> {
        self.start_radius.as_ref()
    }

    pub fn set_start_radius(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("startRadius"));
        };
        self.start_radius = Some(value);
        Ok(())
    }

    #[must_use]
    pub const fn end_radius(&self) -> Option<&ValueInput> {
        self.end_radius.as_ref()
    }

    pub fn set_end_radius(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("endRadius"));
        };
        self.end_radius = Some(value);
        Ok(())
    }

    /// The interior radii (m-z §16.4), in stored (sorted) order.
    #[must_use]
    pub fn mid_radii(&self) -> &[ValueInput] {
        &self.mid_radii
    }

    /// The interior positions (m-z §16.4), unitless fractions in `[0, 1]`, in stored
    /// (sorted) order.
    #[must_use]
    pub fn mid_positions(&self) -> &[ValueInput] {
        &self.mid_positions
    }

    /// `setMidRadii(radii, positions)` (VariableRadius, m-z §16.4):
    /// null **or empty** radii fails with code 3, then the same for positions, then
    /// a length mismatch fails with code 3 (nothing changes). Otherwise the stored
    /// lists are cleared and the pairs are added one by one, in array order, with
    /// the sorted-insert helper (the off-by-one above). No range check on positions
    /// at this layer.
    pub fn set_mid_radii(
        &mut self,
        radii: &[ValueInput],
        positions: &[ValueInput],
    ) -> Result<bool, FeatureError> {
        if radii.is_empty() {
            return Err(FeatureError::NullArgument("radii"));
        }
        if positions.is_empty() {
            return Err(FeatureError::NullArgument("positions"));
        }
        if radii.len() != positions.len() {
            return Err(FeatureError::InvalidArgument("positions"));
        }
        self.mid_positions.clear();
        self.mid_radii.clear();
        for (i, pos) in positions.iter().enumerate() {
            sorted_insert_mid(
                &mut self.mid_positions,
                &mut self.mid_radii,
                pos.clone(),
                radii[i].clone(),
            );
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// Feature-side edge set and state (§7.5–7.7)
// ---------------------------------------------------------------------------

/// The §24.6 parameter roles one edge set creates at `add`, in source order. A
/// constant radius is `TangencyWeight, Radius`; chord `TangencyWeight, ChordLen`;
/// asymmetric `TangencyWeight, EdgeOffset1, EdgeOffset2`; variable radius
/// `TangencyWeight, StartRadius, EndRadius, MidRadius×n, MidParams×n` (m-z §24.6:
/// the radius loop first, then one `MidParams` per mid point).
fn edge_set_roles(kind: FilletEdgeSetKind, mid_count: usize) -> Vec<&'static str> {
    let mut roles = vec!["TangencyWeight"];
    match kind {
        FilletEdgeSetKind::ConstantRadius => roles.push("Radius"),
        FilletEdgeSetKind::ChordLength => roles.push("ChordLen"),
        FilletEdgeSetKind::Asymmetric => {
            roles.push("EdgeOffset1");
            roles.push("EdgeOffset2");
        }
        FilletEdgeSetKind::VariableRadius => {
            roles.push("StartRadius");
            roles.push("EndRadius");
            roles.extend(std::iter::repeat_n("MidRadius", mid_count));
            roles.extend(std::iter::repeat_n("MidParams", mid_count));
        }
    }
    roles
}

/// `FilletEdgeSet` (§7.7) and its subclasses: the feature-side edge set. The
/// parameters are allocated at `add` in the §24.6 order; `tangencyWeight`, `radius`,
/// `chordLength`, the offsets and the variable radii/positions read back as
/// [`ModelParameter`](crate::parameter::ModelParameter) through them.
#[derive(Clone, Debug)]
pub struct FilletEdgeSet {
    kind: FilletEdgeSetKind,
    entities: Vec<BlendEntity>,
    continuity: SurfaceContinuityTypes,
    is_tangent_chain: bool,
    tangency_weight_param: Option<ParamId>,
    radius_param: Option<ParamId>,
    chord_length_param: Option<ParamId>,
    offset_one_param: Option<ParamId>,
    offset_two_param: Option<ParamId>,
    is_flipped: bool,
    start_radius_param: Option<ParamId>,
    end_radius_param: Option<ParamId>,
    mid_positions: Vec<ValueInput>,
    mid_radii: Vec<ValueInput>,
    mid_radius_params: Vec<ParamId>,
    mid_position_params: Vec<ParamId>,
}

impl FilletEdgeSet {
    /// Builds a feature-side edge set from its input and the parameter ids allocated
    /// for it (in the §24.6 order for `kind`).
    fn from_input(input: &FilletEdgeSetInput, params: &[ParamId]) -> Self {
        let mut it = params.iter().copied();
        let tangency_weight_param = it.next();
        let mut set = Self {
            kind: input.kind,
            entities: input.entities.clone(),
            continuity: input.continuity,
            is_tangent_chain: input.is_tangent_chain,
            tangency_weight_param,
            radius_param: None,
            chord_length_param: None,
            offset_one_param: None,
            offset_two_param: None,
            is_flipped: input.is_flipped,
            start_radius_param: None,
            end_radius_param: None,
            mid_positions: input.mid_positions.clone(),
            mid_radii: input.mid_radii.clone(),
            mid_radius_params: Vec::new(),
            mid_position_params: Vec::new(),
        };
        match input.kind {
            FilletEdgeSetKind::ConstantRadius => set.radius_param = it.next(),
            FilletEdgeSetKind::ChordLength => set.chord_length_param = it.next(),
            FilletEdgeSetKind::Asymmetric => {
                set.offset_one_param = it.next();
                set.offset_two_param = it.next();
            }
            FilletEdgeSetKind::VariableRadius => {
                set.start_radius_param = it.next();
                set.end_radius_param = it.next();
                let mid_count = input.mid_radii.len();
                set.mid_radius_params.extend(it.by_ref().take(mid_count));
                set.mid_position_params.extend(it.by_ref().take(mid_count));
            }
        }
        set
    }

    /// The edge-set kind.
    #[must_use]
    pub const fn kind(&self) -> FilletEdgeSetKind {
        self.kind
    }

    /// `edges` (get/set **[RB]**, §7.7).
    #[must_use]
    pub fn edges(&self) -> &[BlendEntity] {
        &self.entities
    }

    /// `isTangentChain` (get/set, §7.7).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// The ungated write of `isTangentChain` (§7.7): the **[RB]**-gated associated
    /// function on [`FilletEdgeSets`] runs the roll-back gate and calls this.
    pub fn apply_is_tangent_chain(&mut self, value: bool) {
        self.is_tangent_chain = value;
    }

    /// `continuity` (get/set, §7.7): Tangent or Curvature.
    #[must_use]
    pub const fn continuity(&self) -> SurfaceContinuityTypes {
        self.continuity
    }

    /// The ungated write of `continuity` (§7.7): accepts exactly Tangent (1) and
    /// Curvature (2), code 3 otherwise; the **[RB]**-gated associated function on
    /// [`FilletEdgeSets`] runs the roll-back gate and calls this.
    pub fn apply_continuity(&mut self, value: SurfaceContinuityTypes) -> Result<(), FeatureError> {
        match value {
            SurfaceContinuityTypes::TangentSurfaceContinuityType
            | SurfaceContinuityTypes::CurvatureSurfaceContinuityType => {
                self.continuity = value;
                Ok(())
            }
            _ => Err(FeatureError::EnumOutOfRange("continuity")),
        }
    }

    /// `tangencyWeight -> ModelParameter` (§7.7): the `TangencyWeight` parameter.
    #[must_use]
    pub const fn tangency_weight_param(&self) -> Option<ParamId> {
        self.tangency_weight_param
    }

    /// Constant radius: the `Radius` parameter (§7.7).
    #[must_use]
    pub const fn radius_param(&self) -> Option<ParamId> {
        self.radius_param
    }

    /// Chord length: the `ChordLen` parameter (§7.7).
    #[must_use]
    pub const fn chord_length_param(&self) -> Option<ParamId> {
        self.chord_length_param
    }

    /// Asymmetric: the `EdgeOffset1` / `EdgeOffset2` parameters (§7.7).
    #[must_use]
    pub const fn offset_one_param(&self) -> Option<ParamId> {
        self.offset_one_param
    }

    #[must_use]
    pub const fn offset_two_param(&self) -> Option<ParamId> {
        self.offset_two_param
    }

    /// Asymmetric: `isFlipped` (get/set **[RB]**, §7.7).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// The ungated write of `isFlipped` (§7.7): the **[RB]**-gated associated
    /// function on [`FilletEdgeSets`] runs the roll-back gate and calls this.
    pub fn apply_is_flipped(&mut self, value: bool) {
        self.is_flipped = value;
    }

    /// Variable radius: the `StartRadius` / `EndRadius` parameters (m-z §16.3).
    #[must_use]
    pub const fn start_radius_param(&self) -> Option<ParamId> {
        self.start_radius_param
    }

    #[must_use]
    pub const fn end_radius_param(&self) -> Option<ParamId> {
        self.end_radius_param
    }

    /// Variable radius: the interior radii (m-z §16.3), in stored order.
    #[must_use]
    pub fn mid_radii(&self) -> &[ValueInput] {
        &self.mid_radii
    }

    /// Variable radius: the interior positions (m-z §16.3), unitless, in stored order.
    #[must_use]
    pub fn mid_positions(&self) -> &[ValueInput] {
        &self.mid_positions
    }

    /// Variable radius: the interior radius parameters (a `ParameterList`).
    #[must_use]
    pub fn mid_radius_params(&self) -> &[ParamId] {
        &self.mid_radius_params
    }

    /// Variable radius: the interior position parameters (a `ParameterList`).
    #[must_use]
    pub fn mid_position_params(&self) -> &[ParamId] {
        &self.mid_position_params
    }
}

/// Full-round face set (§7.8). `setSideFaces` is **not** a public member (U-FI2 —
/// the header refers to it but no header declares it); it is not implemented.
#[derive(Clone, Debug)]
pub struct FullRoundFilletFaceSet {
    center_face: Option<FaceId>,
    side_one_faces: Vec<FaceId>,
    side_two_faces: Vec<FaceId>,
    are_automatic_side_faces: bool,
}

impl FullRoundFilletFaceSet {
    fn new(
        center_face: FaceId,
        side_one_faces: Vec<FaceId>,
        side_two_faces: Vec<FaceId>,
        are_automatic_side_faces: bool,
    ) -> Self {
        Self {
            center_face: Some(center_face),
            side_one_faces,
            side_two_faces,
            are_automatic_side_faces,
        }
    }

    /// `centerFace` **[RB]** (§7.8).
    #[must_use]
    pub const fn center_face(&self) -> Option<FaceId> {
        self.center_face
    }

    /// `sideOneFaces` **[RB]** (§7.8).
    #[must_use]
    pub fn side_one_faces(&self) -> &[FaceId] {
        &self.side_one_faces
    }

    /// `sideTwoFaces` **[RB]** (§7.8).
    #[must_use]
    pub fn side_two_faces(&self) -> &[FaceId] {
        &self.side_two_faces
    }

    /// `areAutomaticSideFaces` (§7.8).
    #[must_use]
    pub const fn are_automatic_side_faces(&self) -> bool {
        self.are_automatic_side_faces
    }

    /// `deleteMe` **[RB]** (§7.8): removes the face set at `index` from a
    /// full-round fillet. The roll-back gate runs first (code 3); the edit then
    /// fails with code 3 when the index names no face set or the fillet would be
    /// left with none (the add refuses a full-round fillet without face sets).
    pub fn delete_me(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.fillet_feature_type != FilletFeatureTypes::FullRoundFilletFeatureType {
            return Err(FeatureError::InternalValidation(
                "face sets exist on full-round fillets only",
            ));
        }
        if index >= state.face_sets.count() {
            return Err(FeatureError::RequestFailed(
                "the face-set index names no face set",
            ));
        }
        if state.face_sets.count() < 2 {
            return Err(FeatureError::RequestFailed(
                "the full-round fillet must keep at least one face set",
            ));
        }
        state.face_sets.face_sets.remove(index);
        mark_recompute(comp, feature);
        Ok(true)
    }
}

/// `FullRoundFilletFaceSets` (§7.8): the face-set sub-collection of a full-round
/// fillet input, or of a feature with **[RB]**. `item`, `count` and `add`.
#[derive(Clone, Debug, Default)]
pub struct FullRoundFilletFaceSets {
    face_sets: Vec<FullRoundFilletFaceSet>,
}

impl FullRoundFilletFaceSets {
    fn new() -> Self {
        Self::default()
    }

    /// `count` (§7.8).
    #[must_use]
    pub fn count(&self) -> usize {
        self.face_sets.len()
    }

    /// `item(index)` (§7.8): `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FullRoundFilletFaceSet> {
        self.face_sets.get(index)
    }

    /// `add(centerFace, sideOneFaces, sideTwoFaces, areAutomaticSideFaces)` (§7.8).
    /// The face set must pass [`check_full_round_face_set`]; a failure records
    /// its code-3 error and returns `None`, adding nothing. There is no silent
    /// fallback: the flag (default true) is stored as given. `comp` resolves the
    /// faces for the adjacency checks.
    pub fn add(
        &mut self,
        comp: &Component,
        center_face: Option<FaceId>,
        side_one_faces: Vec<FaceId>,
        side_two_faces: Vec<FaceId>,
        are_automatic_side_faces: Option<bool>,
    ) -> Option<&FullRoundFilletFaceSet> {
        let automatic = are_automatic_side_faces.unwrap_or(true);
        if let Err(err) = check_full_round_face_set(
            comp,
            center_face,
            &side_one_faces,
            &side_two_faces,
            automatic,
        ) {
            record_feature_error(&err);
            return None;
        }
        let center_face = center_face?;
        self.face_sets.push(FullRoundFilletFaceSet::new(
            center_face,
            side_one_faces,
            side_two_faces,
            automatic,
        ));
        self.face_sets.last()
    }
}

/// The face-set check the full-round input add and the feature add share
/// (§7.8). Each failure is code 3; the checks run in this order:
///
/// 1. the center face is missing;
/// 2. side one is empty (every element is a face by type);
/// 3. side two is empty;
/// 4. a face repeats across the center, side one and side two, in that order;
/// 5. only with automatic side faces: each side holds exactly one face, then
///    side one shares an edge with the center, then side two does.
///
/// Two faces share an edge when one registered body holds both and some edge
/// bounds both. A face no registered body holds cannot be checked and passes.
pub fn check_full_round_face_set(
    comp: &Component,
    center_face: Option<FaceId>,
    side_one_faces: &[FaceId],
    side_two_faces: &[FaceId],
    are_automatic_side_faces: bool,
) -> Result<(), FeatureError> {
    let Some(center) = center_face else {
        return Err(FeatureError::NullArgument("centerFace"));
    };
    if side_one_faces.is_empty() {
        return Err(FeatureError::InvalidArgument(
            "a full-round face set needs a face on side one",
        ));
    }
    if side_two_faces.is_empty() {
        return Err(FeatureError::InvalidArgument(
            "a full-round face set needs a face on side two",
        ));
    }
    let mut seen = vec![center];
    for face in side_one_faces.iter().chain(side_two_faces) {
        if seen.contains(face) {
            return Err(FeatureError::InvalidArgument(
                "a face appears more than once in the full-round face set",
            ));
        }
        seen.push(*face);
    }
    if are_automatic_side_faces {
        if side_one_faces.len() != 1 || side_two_faces.len() != 1 {
            return Err(FeatureError::InvalidArgument(
                "automatic side faces need exactly one face on each side",
            ));
        }
        for side in [side_one_faces[0], side_two_faces[0]] {
            if faces_share_no_edge(comp, center, side) {
                return Err(FeatureError::InvalidArgument(
                    "an automatic side face must share an edge with the center face",
                ));
            }
        }
    }
    Ok(())
}

/// Whether two faces resolve and share no edge. Faces of different bodies share
/// none; a face no body holds cannot be judged (`false`).
fn faces_share_no_edge(comp: &Component, a: FaceId, b: FaceId) -> bool {
    let (Some((body_a, geometry)), Some((body_b, _))) = (comp.face_owner(a), comp.face_owner(b))
    else {
        return false;
    };
    if body_a != body_b {
        return true;
    }
    !cw_topology::traversal::adjacent_faces(geometry.topology(), a).contains(&b)
}

/// The rule-fillet state of a `RuleFilletFeatureType` feature (m-z §9.6
/// `RuleFilletSettings`).
///
/// A constant-radius rule fillet owns one parameter, `Radius`; an asymmetric one
/// owns `EdgeOffset1` then `EdgeOffset2`. There is no tangency weight.
#[derive(Clone, Debug)]
pub struct RuleFilletState {
    rule_type: RuleFilletRuleTypes,
    is_constant_radius: bool,
    radius: Option<ParamId>,
    offset_one: Option<ParamId>,
    offset_two: Option<ParamId>,
    topology_type: RuleFilletTopologyTypes,
    faces_or_features: Vec<BlendEntity>,
    faces_or_features_one: Vec<BlendEntity>,
    faces_or_features_two: Vec<BlendEntity>,
}

impl RuleFilletState {
    /// A fresh rule state: AllEdges, constant radius, no data (the input
    /// constructor's shape).
    fn new() -> Self {
        Self {
            rule_type: RuleFilletRuleTypes::default(),
            is_constant_radius: true,
            radius: None,
            offset_one: None,
            offset_two: None,
            topology_type: RuleFilletTopologyTypes::default(),
            faces_or_features: Vec::new(),
            faces_or_features_one: Vec::new(),
            faces_or_features_two: Vec::new(),
        }
    }

    /// Builds the state from a rule-fillet input (the `addRuleFillet` /
    /// `convert` path); the parameters are created by [`apply_rule_values`].
    fn from_input(input: &RuleFilletFeatureInput) -> Self {
        Self {
            rule_type: input.rule_type,
            is_constant_radius: input.radius.is_some(),
            radius: None,
            offset_one: None,
            offset_two: None,
            topology_type: input.topology_type,
            faces_or_features: input.faces_or_features.clone(),
            faces_or_features_one: input.faces_or_features_one.clone(),
            faces_or_features_two: input.faces_or_features_two.clone(),
        }
    }

    /// Every parameter this rule fillet owns.
    fn param_ids(&self) -> Vec<ParamId> {
        [self.radius, self.offset_one, self.offset_two]
            .into_iter()
            .flatten()
            .collect()
    }

    /// `ruleType` (read-only, m-z §9.6).
    #[must_use]
    pub const fn rule_type(&self) -> RuleFilletRuleTypes {
        self.rule_type
    }

    /// `isConstantRadius` (read-only; the header implies a setter, none is declared).
    #[must_use]
    pub const fn is_constant_radius(&self) -> bool {
        self.is_constant_radius
    }

    /// `radius` (read-only): the `Radius` parameter; null when the fillet is
    /// asymmetric (m-z §9.6).
    #[must_use]
    pub const fn radius(&self) -> Option<ParamId> {
        if self.is_constant_radius {
            self.radius
        } else {
            None
        }
    }

    /// `asymmetricOffsetOne` / `asymmetricOffsetTwo` (read-only): the
    /// `EdgeOffset1` / `EdgeOffset2` parameters; null when the fillet is
    /// constant-radius (m-z §9.6).
    #[must_use]
    pub const fn asymmetric_offset_one(&self) -> Option<ParamId> {
        if self.is_constant_radius {
            None
        } else {
            self.offset_one
        }
    }

    #[must_use]
    pub const fn asymmetric_offset_two(&self) -> Option<ParamId> {
        if self.is_constant_radius {
            None
        } else {
            self.offset_two
        }
    }

    /// `topologyType` (RW on the feature; needs rollTo — the setters run the
    /// gate).
    #[must_use]
    pub const fn topology_type(&self) -> RuleFilletTopologyTypes {
        self.topology_type
    }

    /// `facesOrFeatures` (read-only). Returns an empty array when it does not match
    /// the rule type (m-z §9.6: the getters are **not** rollTo-gated).
    #[must_use]
    pub fn faces_or_features(&self) -> &[BlendEntity] {
        match self.rule_type {
            RuleFilletRuleTypes::AllEdgesRuleFilletRuleType => &self.faces_or_features,
            RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType => &[],
        }
    }

    /// `facesOrFeaturesOne` / `facesOrFeaturesTwo` (read-only; empty on rule
    /// mismatch, m-z §9.6).
    #[must_use]
    pub fn faces_or_features_one(&self) -> &[BlendEntity] {
        match self.rule_type {
            RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType => {
                &self.faces_or_features_one
            }
            RuleFilletRuleTypes::AllEdgesRuleFilletRuleType => &[],
        }
    }

    #[must_use]
    pub fn faces_or_features_two(&self) -> &[BlendEntity] {
        match self.rule_type {
            RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType => {
                &self.faces_or_features_two
            }
            RuleFilletRuleTypes::AllEdgesRuleFilletRuleType => &[],
        }
    }
}

/// `FilletState` (§7.5): the stored fillet state of a live fillet feature. Only the
/// fields matching [`fillet_feature_type`](Self::fillet_feature_type) are populated.
#[derive(Clone, Debug)]
pub struct FilletState {
    fillet_feature_type: FilletFeatureTypes,
    is_rolling_ball_corner: bool,
    // U-FI1: the legacy input flags. After `add` the feature reports `isG2` false and
    // `isTangentChain` true regardless of the input's separate flags.
    legacy_is_g2: bool,
    legacy_is_tangent_chain: bool,
    edge_sets: Vec<FilletEdgeSet>,
    face_sets: FullRoundFilletFaceSets,
    rule: Option<RuleFilletState>,
}

impl FilletState {
    fn new(fillet_feature_type: FilletFeatureTypes, is_rolling_ball_corner: bool) -> Self {
        Self {
            fillet_feature_type,
            is_rolling_ball_corner,
            // U-FI1: after add, isG2 false / isTangentChain true.
            legacy_is_g2: false,
            legacy_is_tangent_chain: true,
            edge_sets: Vec::new(),
            face_sets: FullRoundFilletFaceSets::new(),
            rule: match fillet_feature_type {
                FilletFeatureTypes::RuleFilletFeatureType => Some(RuleFilletState::new()),
                _ => None,
            },
        }
    }

    /// The fillet kind (§7.5 `filletFeatureType`).
    #[must_use]
    pub const fn fillet_feature_type(&self) -> FilletFeatureTypes {
        self.fillet_feature_type
    }

    /// `isRollingBallCorner` (§7.2/§7.5): rolling-ball versus setback corners. A
    /// rule fillet reads the stored flag only while it has a radius.
    #[must_use]
    pub const fn is_rolling_ball_corner(&self) -> bool {
        match &self.rule {
            Some(rule) => self.is_rolling_ball_corner && rule.is_constant_radius,
            None => self.is_rolling_ball_corner,
        }
    }

    /// The retired `isG2` flag (U-FI1): reads false after add.
    #[must_use]
    pub const fn legacy_is_g2(&self) -> bool {
        self.legacy_is_g2
    }

    /// The retired `isTangentChain` flag (U-FI1): reads true after add.
    #[must_use]
    pub const fn legacy_is_tangent_chain(&self) -> bool {
        self.legacy_is_tangent_chain
    }

    /// `edgeSets` (§7.5–7.6): the ordered edge sets.
    #[must_use]
    pub fn edge_sets(&self) -> &[FilletEdgeSet] {
        &self.edge_sets
    }

    /// `fullRoundFilletFaceSets` (§7.5): null unless the type is full round.
    #[must_use]
    pub const fn face_sets(&self) -> &FullRoundFilletFaceSets {
        &self.face_sets
    }

    /// `ruleFilletSettings` (§7.5): null unless the type is rule.
    #[must_use]
    pub const fn rule(&self) -> Option<&RuleFilletState> {
        self.rule.as_ref()
    }
}

// ---------------------------------------------------------------------------
// FilletEdgeSetInputs (§7.3): the input-side sub-collection
// ---------------------------------------------------------------------------

/// `FilletEdgeSetInputs` (§7.3): the input-side edge-set sub-collection. Order is
/// the creation order. `item(index)` returns `None` when out of range — the §7.3
/// specific note, modelled as `None` with **no** error (unlike the shared §1.2
/// collection pattern, where out-of-range is code 3).
#[derive(Clone, Debug, Default)]
pub struct FilletEdgeSetInputs {
    inputs: Vec<FilletEdgeSetInput>,
}

impl FilletEdgeSetInputs {
    fn new() -> Self {
        Self::default()
    }

    /// `count` (§7.3).
    #[must_use]
    pub fn count(&self) -> usize {
        self.inputs.len()
    }

    /// `item(index)` (§7.3): `None` when out of range (no error).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FilletEdgeSetInput> {
        self.inputs.get(index)
    }

    /// The mutable item at `index`, `None` when out of range.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut FilletEdgeSetInput> {
        self.inputs.get_mut(index)
    }

    /// The stored inputs in creation order (§7.3).
    #[must_use]
    pub fn as_slice(&self) -> &[FilletEdgeSetInput] {
        &self.inputs
    }

    /// `addConstantRadiusEdgeSet(entities, radius, isTangentChain)` (§7.3): returns
    /// the new input's index (the API returns the set object at that index).
    pub fn add_constant_radius_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        radius: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::ConstantRadius);
        input.set_entities(entities);
        input.radius = Some(radius);
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }

    /// `addChordLengthEdgeSet(entities, chordLength, isTangentChain)` (§7.3).
    pub fn add_chord_length_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        chord_length: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::ChordLength);
        input.set_entities(entities);
        input.chord_length = Some(chord_length);
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }

    /// `addAsymmetricRadiusEdgeSet(entities, offsetOne, offsetTwo, isTangentChain)`
    /// (§7.3).
    pub fn add_asymmetric_radius_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        offset_one: ValueInput,
        offset_two: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::Asymmetric);
        input.set_entities(entities);
        input.offset_one = Some(offset_one);
        input.offset_two = Some(offset_two);
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }

    /// `addVariableRadiusEdgeSet(tangentEdges, startRadius, endRadius,
    /// isTangentChain)` (§7.3, m-z §16.4): intermediate positions and radii are
    /// added on the returned object (`item(index)` then `set_mid_radii`).
    pub fn add_variable_radius_edge_set(
        &mut self,
        tangent_edges: Vec<BlendEntity>,
        start_radius: ValueInput,
        end_radius: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::VariableRadius);
        input.set_entities(tangent_edges);
        input.start_radius = Some(start_radius);
        input.end_radius = Some(end_radius);
        input.is_tangent_chain = is_tangent_chain;
        self.inputs.push(input);
        self.inputs.len() - 1
    }
}

// ---------------------------------------------------------------------------
// Inputs (§7.2, §7.8, m-z §9.6)
// ---------------------------------------------------------------------------

/// `FilletFeatureInput` (§7.2): the current way to define a type-0 fillet. Add edge
/// sets through [`edge_set_inputs`](Self::edge_set_inputs).
#[derive(Clone, Debug)]
pub struct FilletFeatureInput {
    edge_set_inputs: FilletEdgeSetInputs,
    // U-FI3: default **true** (the constructor initializes it to true).
    is_rolling_ball_corner: bool,
    // Retired legacy flags (§7.2): isG2 default false, isTangentChain default true.
    legacy_is_g2: bool,
    legacy_is_tangent_chain: bool,
    target_base_feature: Option<FeatureId>,
}

impl FilletFeatureInput {
    fn new() -> Self {
        Self {
            edge_set_inputs: FilletEdgeSetInputs::new(),
            is_rolling_ball_corner: true, // U-FI3
            legacy_is_g2: false,
            legacy_is_tangent_chain: true,
            target_base_feature: None,
        }
    }

    /// `edgeSetInputs` (§7.2): the current way to define the fillet.
    #[must_use]
    pub const fn edge_set_inputs(&self) -> &FilletEdgeSetInputs {
        &self.edge_set_inputs
    }

    pub const fn edge_set_inputs_mut(&mut self) -> &mut FilletEdgeSetInputs {
        &mut self.edge_set_inputs
    }

    /// `isRollingBallCorner` (§7.2): default **true** (U-FI3). Asymmetric edge sets
    /// always use setback and ignore this.
    #[must_use]
    pub const fn is_rolling_ball_corner(&self) -> bool {
        self.is_rolling_ball_corner
    }

    pub const fn set_is_rolling_ball_corner(&mut self, value: bool) {
        self.is_rolling_ball_corner = value;
    }

    /// `targetBaseFeature` (§1.4).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }

    /// The retired `isG2` flag (§7.2, U-FI1): default false.
    #[must_use]
    pub const fn is_g2(&self) -> bool {
        self.legacy_is_g2
    }

    pub const fn set_is_g2(&mut self, value: bool) {
        self.legacy_is_g2 = value;
    }

    /// The retired `isTangentChain` flag (§7.2): default true; the setter only stores
    /// the flag.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.legacy_is_tangent_chain
    }

    pub const fn set_is_tangent_chain(&mut self, value: bool) {
        self.legacy_is_tangent_chain = value;
    }

    /// **RETIRED** (still works): use [`edge_set_inputs`](Self::edge_set_inputs).
    pub fn add_constant_radius_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        radius: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        self.edge_set_inputs
            .add_constant_radius_edge_set(entities, radius, is_tangent_chain)
    }

    /// **RETIRED** (still works): use [`edge_set_inputs`](Self::edge_set_inputs).
    pub fn add_chord_length_edge_set(
        &mut self,
        entities: Vec<BlendEntity>,
        chord_length: ValueInput,
        is_tangent_chain: bool,
    ) -> usize {
        self.edge_set_inputs
            .add_chord_length_edge_set(entities, chord_length, is_tangent_chain)
    }
}

/// `FullRoundFilletFeatureInput` (§7.8): the full-round fillet input.
#[derive(Clone, Debug)]
pub struct FullRoundFilletFeatureInput {
    face_sets: FullRoundFilletFaceSets,
    target_base_feature: Option<FeatureId>,
}

impl FullRoundFilletFeatureInput {
    fn new() -> Self {
        Self {
            face_sets: FullRoundFilletFaceSets::new(),
            target_base_feature: None,
        }
    }

    /// `faceSets` (§7.8).
    #[must_use]
    pub const fn face_sets(&self) -> &FullRoundFilletFaceSets {
        &self.face_sets
    }

    pub const fn face_sets_mut(&mut self) -> &mut FullRoundFilletFaceSets {
        &mut self.face_sets
    }

    /// `targetBaseFeature` (§1.4, §7.8).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

/// `RuleFilletFeatureInput` (m-z §9.6): created from the `FilletFeatures` side; the
/// constructor zeroes `topologyType` and `isRollingBallCorner` and
/// starts `ruleType` at `AllEdges` (0). `radius` and both asymmetric offsets start
/// null and their getters return null without an error.
#[derive(Clone, Debug)]
pub struct RuleFilletFeatureInput {
    rule_type: RuleFilletRuleTypes,
    is_constant_radius: bool,
    radius: Option<ValueInput>,
    offset_one: Option<ValueInput>,
    offset_two: Option<ValueInput>,
    topology_type: RuleFilletTopologyTypes,
    is_rolling_ball_corner: bool,
    faces_or_features: Vec<BlendEntity>,
    faces_or_features_one: Vec<BlendEntity>,
    faces_or_features_two: Vec<BlendEntity>,
    target_base_feature: Option<FeatureId>,
}

impl RuleFilletFeatureInput {
    fn new() -> Self {
        Self {
            rule_type: RuleFilletRuleTypes::AllEdgesRuleFilletRuleType,
            is_constant_radius: true,
            radius: None,
            offset_one: None,
            offset_two: None,
            topology_type: RuleFilletTopologyTypes::default(),
            is_rolling_ball_corner: false,
            faces_or_features: Vec::new(),
            faces_or_features_one: Vec::new(),
            faces_or_features_two: Vec::new(),
            target_base_feature: None,
        }
    }

    /// `ruleType` (read-only; set indirectly by the `setBy*` methods). Starts
    /// `AllEdgesRuleFilletRuleType` (0).
    #[must_use]
    pub const fn rule_type(&self) -> RuleFilletRuleTypes {
        self.rule_type
    }

    /// `radius` (get): null when the fillet is asymmetric (m-z §9.6).
    #[must_use]
    pub const fn radius(&self) -> Option<&ValueInput> {
        if self.is_constant_radius {
            self.radius.as_ref()
        } else {
            None
        }
    }

    /// `radius` (set): makes the fillet constant-radius and discards any asymmetric
    /// data. A real is in cm; a string may carry units.
    pub fn set_radius(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("radius"));
        };
        self.radius = Some(value);
        self.is_constant_radius = true;
        self.offset_one = None;
        self.offset_two = None;
        Ok(())
    }

    /// `asymmetricOffsetOne` / `asymmetricOffsetTwo` (get): null when the fillet is
    /// constant-radius (m-z §9.6).
    #[must_use]
    pub const fn asymmetric_offset_one(&self) -> Option<&ValueInput> {
        if self.is_constant_radius {
            None
        } else {
            self.offset_one.as_ref()
        }
    }

    #[must_use]
    pub const fn asymmetric_offset_two(&self) -> Option<&ValueInput> {
        if self.is_constant_radius {
            None
        } else {
            self.offset_two.as_ref()
        }
    }

    /// `setAsymmetricOffsets(offsetOne, offsetTwo)` (m-z §9.6): a real is in cm; a
    /// string may carry units. Makes the fillet asymmetric and discards the radius.
    pub fn set_asymmetric_offsets(
        &mut self,
        offset_one: Option<ValueInput>,
        offset_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let (Some(o1), Some(o2)) = (offset_one, offset_two) else {
            return Err(FeatureError::NullArgument("offsetOne"));
        };
        self.offset_one = Some(o1);
        self.offset_two = Some(o2);
        self.is_constant_radius = false;
        self.radius = None;
        Ok(true)
    }

    /// `topologyType` (get/set, m-z §9.6): the setter accepts only 0, 1 or 2 and
    /// fails with code 3 otherwise.
    #[must_use]
    pub const fn topology_type(&self) -> RuleFilletTopologyTypes {
        self.topology_type
    }

    pub fn set_topology_type(
        &mut self,
        value: RuleFilletTopologyTypes,
    ) -> Result<(), FeatureError> {
        self.topology_type = value;
        Ok(())
    }

    /// `isRollingBallCorner` (m-z §9.6): default **false** (zeroed by the
    /// constructor). true: rolling-ball corners; false: setback corners.
    #[must_use]
    pub const fn is_rolling_ball_corner(&self) -> bool {
        self.is_rolling_ball_corner
    }

    pub const fn set_is_rolling_ball_corner(&mut self, value: bool) {
        self.is_rolling_ball_corner = value;
    }

    /// `facesOrFeatures` (AllEdges rule only), `facesOrFeaturesOne` /
    /// `facesOrFeaturesTwo` (BetweenFacesOrFeatures rule only) (m-z §9.6).
    #[must_use]
    pub fn faces_or_features(&self) -> &[BlendEntity] {
        &self.faces_or_features
    }

    #[must_use]
    pub fn faces_or_features_one(&self) -> &[BlendEntity] {
        &self.faces_or_features_one
    }

    #[must_use]
    pub fn faces_or_features_two(&self) -> &[BlendEntity] {
        &self.faces_or_features_two
    }

    /// `setByAllEdges(facesOrFeatures)` (m-z §9.6): sets `ruleType` to AllEdges.
    pub fn set_by_all_edges(&mut self, faces_or_features: Vec<BlendEntity>) -> bool {
        self.faces_or_features = faces_or_features;
        self.rule_type = RuleFilletRuleTypes::AllEdgesRuleFilletRuleType;
        true
    }

    /// `setByBetweenFacesOrFeatures(one, two)` (m-z §9.6): sets `ruleType` to
    /// BetweenFacesOrFeatures.
    pub fn set_by_between_faces_or_features(
        &mut self,
        one: Vec<BlendEntity>,
        two: Vec<BlendEntity>,
    ) -> bool {
        self.faces_or_features_one = one;
        self.faces_or_features_two = two;
        self.rule_type = RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType;
        true
    }

    /// `targetBaseFeature` (§1.4, m-z §9.6).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

// ---------------------------------------------------------------------------
// Add-time validation (§7.4, §24.7) and the shared build helpers
// ---------------------------------------------------------------------------

/// Evaluates an add-time `ValueInput` as a parameter value: a real reads as
/// itself (already in the internal unit — cm for lengths, unitless for weights);
/// a string evaluates with no variables in the centimeter-gram system (§1.7, the
/// same path [`crate::parameter::ModelParameter::value`] takes).
fn eval_add_time_value(value: &ValueInput, units: &'static str) -> Result<f64, FeatureError> {
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => {
            let context = UnitContext::for_system(UnitSystem::CentimeterGram);
            evaluate_expression(text, units, &context, &NoVariables)
                .map_err(|e| FeatureError::Expression(e.to_string()))
        }
    }
}

/// The §7.4 tangency-weight check at `add` (U-FI4): the weight is evaluated as a
/// unitless parameter value and checked against `[0.1, 2.0]` with a 1e-6 slack —
/// a value below 0.1 by at least 1e-6 fails code 3, a value above 2.0 by at
/// least 1e-6 fails code 3. So 0.0999995 and 2.0000005 pass the API check and
/// meet the kernel bounds at compute (health `FILLET_TAN_WEIGHT_OUT_OF_RANGE`),
/// while 0.099999 and 2.000001 (a difference of exactly 1e-6, up to floating-point
/// rounding of the subtraction) fail here.
fn check_tangency_weight_at_add(value: &ValueInput) -> Result<(), FeatureError> {
    let weight = eval_add_time_value(value, "")?;
    if weight <= 0.1 - 1e-6 || weight >= 2.0 + 1e-6 {
        return Err(FeatureError::InvalidArgument("tangencyWeight"));
    }
    Ok(())
}

/// The §7.4 constant-radius check at `add`: a radius that evaluates to 0 or less
/// fails code 3 (the constant-radius request builder rejects it).
fn check_positive_radius_at_add(value: &ValueInput) -> Result<(), FeatureError> {
    let radius = eval_add_time_value(value, "cm")?;
    if radius <= 0.0 {
        return Err(FeatureError::InvalidArgument("radius"));
    }
    Ok(())
}

/// The settled add-time checks on one edge-set input (§7.4): the tangency weight
/// and (constant radius only) the radius. The variable-radius mid data carries no
/// range check at this layer (m-z §16.4: values outside `[0, 1]` are decided by
/// the recompute).
fn check_edge_set_at_add(input: &FilletEdgeSetInput) -> Result<(), FeatureError> {
    let Some(weight) = input.tangency_weight.as_ref() else {
        return Err(FeatureError::InternalValidation(
            "edge-set input without a tangency weight",
        ));
    };
    check_tangency_weight_at_add(weight)?;
    if input.kind == FilletEdgeSetKind::ConstantRadius {
        let Some(radius) = input.radius.as_ref() else {
            return Err(FeatureError::InternalValidation(
                "constant-radius edge set without a radius",
            ));
        };
        check_positive_radius_at_add(radius)?;
    }
    Ok(())
}

/// Marks the feature for recompute (finding 3): every settled edit sets the flag.
fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

/// Builds one feature-side edge set from its input (§24.6): the add-time checks
/// run first, then the set's parameters are allocated in the settled creation
/// order (the roles of [`edge_set_roles`]), the settled expressions overwrite the
/// placeholders, and the parameter ids are registered on the feature so
/// [`FilletEdgeSet::delete_me`] and [`Component::delete_me`] free them with it.
/// A set with no entities creates no parameters.
fn build_edge_set(
    comp: &mut Component,
    feature: FeatureId,
    input: &FilletEdgeSetInput,
) -> Result<FilletEdgeSet, FeatureError> {
    check_edge_set_at_add(input)?;
    if input.entities.is_empty() {
        return Ok(FilletEdgeSet::from_input(input, &[]));
    }

    // The §24.6 parameters of this set, in creation order.
    let mid_count = input.mid_radii.len();
    let roles = edge_set_roles(input.kind, mid_count);
    let mut params = Vec::with_capacity(roles.len());
    for role in roles {
        let pid = comp.allocate_param(role, "0");
        params.push(pid);
    }
    write_edge_set_values(comp, &params, input);

    // The parameters belong to the feature: they are freed with it.
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.extend(params.iter().copied());
    }

    Ok(FilletEdgeSet::from_input(input, &params))
}

/// Writes an edge-set input's values into its parameters, given in the
/// [`edge_set_roles`] order.
fn write_edge_set_values(comp: &mut Component, params: &[ParamId], input: &FilletEdgeSetInput) {
    let mut it = params.iter().copied();
    if let (Some(pid), Some(weight)) = (it.next(), input.tangency_weight.as_ref()) {
        comp.write_value(pid, weight);
    }
    match input.kind {
        FilletEdgeSetKind::ConstantRadius => {
            if let (Some(pid), Some(radius)) = (it.next(), input.radius.as_ref()) {
                comp.write_value(pid, radius);
            }
        }
        FilletEdgeSetKind::ChordLength => {
            if let (Some(pid), Some(chord)) = (it.next(), input.chord_length.as_ref()) {
                comp.write_value(pid, chord);
            }
        }
        FilletEdgeSetKind::Asymmetric => {
            if let (Some(pid), Some(offset)) = (it.next(), input.offset_one.as_ref()) {
                comp.write_value(pid, offset);
            }
            if let (Some(pid), Some(offset)) = (it.next(), input.offset_two.as_ref()) {
                comp.write_value(pid, offset);
            }
        }
        FilletEdgeSetKind::VariableRadius => {
            if let (Some(pid), Some(radius)) = (it.next(), input.start_radius.as_ref()) {
                comp.write_value(pid, radius);
            }
            if let (Some(pid), Some(radius)) = (it.next(), input.end_radius.as_ref()) {
                comp.write_value(pid, radius);
            }
            // The radius loop: one `MidRadius` per mid point; then one `MidParams`
            // per mid point, holding the mid point's position (m-z §24.6).
            for radius in &input.mid_radii {
                if let Some(pid) = it.next() {
                    comp.write_value(pid, radius);
                }
            }
            for position in &input.mid_positions {
                if let Some(pid) = it.next() {
                    comp.write_value(pid, position);
                }
            }
        }
    }
}

/// Frees parameters a fillet owned: they leave the registry (the names stay
/// burned, U-GEN4) and the feature's parameter list.
fn free_params(comp: &mut Component, feature: FeatureId, pids: &[ParamId]) {
    for pid in pids {
        comp.remove_param(*pid);
    }
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.retain(|pid| !pids.contains(pid));
    }
}

/// Allocates parameters with the given roles and registers them on the feature.
fn allocate_params(
    comp: &mut Component,
    feature: FeatureId,
    roles: &[&'static str],
) -> Vec<ParamId> {
    let params: Vec<ParamId> = roles
        .iter()
        .map(|role| comp.allocate_param(role, "0"))
        .collect();
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.extend(params.iter().copied());
    }
    params
}

/// Rebuilds a fillet's edge sets for an edit (`convert`): each new input that
/// matches an unused old set by kind and entities takes over that set's
/// parameters, updated in place; a new input with no match gets fresh
/// parameters in role order; the parameters of every old set left unmatched are
/// freed. Every input passes the add-time checks before anything changes.
fn rebuild_edge_sets(
    comp: &mut Component,
    feature: FeatureId,
    old: Vec<FilletEdgeSet>,
    inputs: &[FilletEdgeSetInput],
) -> Result<Vec<FilletEdgeSet>, FeatureError> {
    for input in inputs {
        check_edge_set_at_add(input)?;
    }
    let mut old: Vec<Option<FilletEdgeSet>> = old.into_iter().map(Some).collect();
    let mut sets = Vec::with_capacity(inputs.len());
    for input in inputs {
        let matched = old.iter_mut().find(|slot| {
            slot.as_ref()
                .is_some_and(|set| set.kind == input.kind && set.entities == input.entities)
        });
        let set = match matched.and_then(Option::take) {
            Some(previous) => refill_edge_set(comp, feature, previous, input),
            None => build_edge_set(comp, feature, input)?,
        };
        sets.push(set);
    }
    let unmatched: Vec<ParamId> = old
        .into_iter()
        .flatten()
        .flat_map(|set| set.all_param_ids())
        .collect();
    free_params(comp, feature, &unmatched);
    Ok(sets)
}

/// A matched edge set takes the new input's values in its own parameters; a
/// variable set whose mid-point count changes appends or drops the trailing
/// `MidRadius` / `MidParams` parameters.
fn refill_edge_set(
    comp: &mut Component,
    feature: FeatureId,
    previous: FilletEdgeSet,
    input: &FilletEdgeSetInput,
) -> FilletEdgeSet {
    let mut set = FilletEdgeSet::from_input(input, &[]);
    set.tangency_weight_param = previous.tangency_weight_param;
    set.radius_param = previous.radius_param;
    set.chord_length_param = previous.chord_length_param;
    set.offset_one_param = previous.offset_one_param;
    set.offset_two_param = previous.offset_two_param;
    set.start_radius_param = previous.start_radius_param;
    set.end_radius_param = previous.end_radius_param;
    set.mid_radius_params = previous.mid_radius_params;
    set.mid_position_params = previous.mid_position_params;
    if set.tangency_weight_param.is_some() {
        resize_mid_params(comp, feature, &mut set);
        let params = set.all_param_ids();
        write_edge_set_values(comp, &params, input);
    }
    set
}

/// Brings a variable set's mid-point parameter lists to the length of its mid
/// value lists: growth appends `MidRadius` then `MidParams` at the end of the
/// feature's parameters, shrinking frees the last of each.
fn resize_mid_params(comp: &mut Component, feature: FeatureId, set: &mut FilletEdgeSet) {
    let wanted = set.mid_radii.len();
    while set.mid_radius_params.len() < wanted {
        let pids = allocate_params(comp, feature, &["MidRadius", "MidParams"]);
        set.mid_radius_params.push(pids[0]);
        set.mid_position_params.push(pids[1]);
    }
    while set.mid_radius_params.len() > wanted {
        let freed: Vec<ParamId> = [set.mid_radius_params.pop(), set.mid_position_params.pop()]
            .into_iter()
            .flatten()
            .collect();
        free_params(comp, feature, &freed);
    }
}

/// Rewrites a variable set's mid parameters by position from its sorted value
/// lists.
fn rewrite_mid_values(comp: &mut Component, set: &FilletEdgeSet) {
    for (pid, value) in set.mid_radius_params.iter().zip(&set.mid_radii) {
        comp.write_value(*pid, value);
    }
    for (pid, value) in set.mid_position_params.iter().zip(&set.mid_positions) {
        comp.write_value(*pid, value);
    }
}

/// The rule-fillet values (§9.6): a constant-radius fillet owns `Radius`, an
/// asymmetric one `EdgeOffset1` then `EdgeOffset2`. Parameters of the right kind
/// are kept and take the new values; parameters of the other kind are freed and
/// the missing ones created.
fn apply_rule_values(
    comp: &mut Component,
    feature: FeatureId,
    rule: &mut RuleFilletState,
    radius: Option<&ValueInput>,
    offsets: Option<(&ValueInput, &ValueInput)>,
) {
    if let Some(radius) = radius {
        let stale: Vec<ParamId> = [rule.offset_one.take(), rule.offset_two.take()]
            .into_iter()
            .flatten()
            .collect();
        free_params(comp, feature, &stale);
        let pid = match rule.radius {
            Some(pid) => pid,
            None => allocate_params(comp, feature, &["Radius"])[0],
        };
        comp.write_value(pid, radius);
        rule.radius = Some(pid);
        rule.is_constant_radius = true;
    } else if let Some((one, two)) = offsets {
        let stale: Vec<ParamId> = rule.radius.take().into_iter().collect();
        free_params(comp, feature, &stale);
        let (p1, p2) = match (rule.offset_one, rule.offset_two) {
            (Some(p1), Some(p2)) => (p1, p2),
            _ => {
                let pids = allocate_params(comp, feature, &["EdgeOffset1", "EdgeOffset2"]);
                (pids[0], pids[1])
            }
        };
        comp.write_value(p1, one);
        comp.write_value(p2, two);
        rule.offset_one = Some(p1);
        rule.offset_two = Some(p2);
        rule.is_constant_radius = false;
    }
}

/// The `addRuleFillet` input checks after the design check (m-z §9.6), each
/// code 3: neither a radius nor both offsets; an empty list for the rule (the
/// all-edges list, or the first then the second between list); a list element
/// that is neither a face nor a feature. The enum ranges are checked by type.
fn check_rule_input(input: &RuleFilletFeatureInput) -> Result<(), FeatureError> {
    if input.radius.is_none() && (input.offset_one.is_none() || input.offset_two.is_none()) {
        return Err(FeatureError::InvalidArgument(
            "a rule fillet needs a radius or both offsets",
        ));
    }
    let lists: Vec<&[BlendEntity]> = match input.rule_type {
        RuleFilletRuleTypes::AllEdgesRuleFilletRuleType => vec![&input.faces_or_features],
        RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType => {
            vec![&input.faces_or_features_one, &input.faces_or_features_two]
        }
    };
    for list in &lists {
        if list.is_empty() {
            return Err(FeatureError::InvalidArgument(
                "a rule fillet needs faces or features to select its edges",
            ));
        }
    }
    for list in lists {
        if list.iter().any(|e| matches!(e, BlendEntity::Edge(_))) {
            return Err(FeatureError::InvalidArgument(
                "a rule fillet selects with faces or features only",
            ));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// FilletEdgeSets (§7.6): the feature-side edge-set collection
// ---------------------------------------------------------------------------

/// `FilletEdgeSets` (§7.6): the edge-set sub-collection of an existing fillet
/// feature. Reads run through the handle; every add is **[RB]** and the add
/// methods are associated functions taking `&mut Component` (the hole pattern) —
/// each runs the roll-back gate **first**, then the same argument checks as the
/// input side (§24.7). An add returns the index of the new set (the API returns
/// the set object at that index; a handle borrow would outlive the component
/// borrow), addressing it through [`FilletEdgeSets::item`].
#[derive(Clone, Copy, Debug)]
pub struct FilletEdgeSets<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> FilletEdgeSets<'a> {
    fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§7.6): the edge sets of a plain fillet, the one rule entry of a
    /// rule fillet, the face sets of a full-round fillet.
    pub fn count(&self) -> usize {
        self.comp
            .fillet_state(self.feature)
            .map_or(0, |state| match state.fillet_feature_type {
                FilletFeatureTypes::FilletFeatureType => state.edge_sets.len(),
                FilletFeatureTypes::RuleFilletFeatureType => 1,
                FilletFeatureTypes::FullRoundFilletFeatureType => state.face_sets.count(),
            })
    }

    /// `item(index)` (§7.6): out of range → code 3, a dead slot → code 2 (§1.2).
    /// A rule or full-round fillet has no edge-set records: code 2.
    pub fn item(&self, index: usize) -> Result<&'a FilletEdgeSet, FeatureError> {
        let Some(state) = self.comp.fillet_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.fillet_feature_type != FilletFeatureTypes::FilletFeatureType {
            return Err(FeatureError::InternalValidation(
                "this fillet kind has no edge-set records",
            ));
        }
        state.edge_sets.get(index).ok_or(FeatureError::BadIndex)
    }

    /// The stored sets in creation order (§7.6).
    pub fn items(&self) -> Vec<&'a FilletEdgeSet> {
        self.comp
            .fillet_state(self.feature)
            .map_or_else(Vec::new, |state| state.edge_sets.iter().collect())
    }

    /// `addConstantRadiusEdgeSet(entities, radius, isTangentChain)` (§7.6): gate
    /// first, then the input-side checks; returns the new set's index.
    pub fn add_constant_radius_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        radius: &ValueInput,
        is_tangent_chain: bool,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::ConstantRadius);
        input.set_entities(entities);
        input.set_radius(Some(radius.clone()))?;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// `addChordLengthEdgeSet(entities, chordLength, isTangentChain)` (§7.6).
    pub fn add_chord_length_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        chord_length: &ValueInput,
        is_tangent_chain: bool,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::ChordLength);
        input.set_entities(entities);
        input.set_chord_length(Some(chord_length.clone()))?;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// `addAsymmetricRadiusEdgeSet(entities, offsetOne, offsetTwo, isTangentChain)`
    /// (§7.6).
    pub fn add_asymmetric_radius_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<BlendEntity>,
        offset_one: &ValueInput,
        offset_two: &ValueInput,
        is_tangent_chain: bool,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::Asymmetric);
        input.set_entities(entities);
        input.set_asymmetric_offsets(Some(offset_one.clone()), Some(offset_two.clone()))?;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// `addVariableRadiusEdgeSet(tangentEdges, startRadius, endRadius, positions,
    /// radii, isTangentChain)` (§7.6): `positions` and `radii` must have equal
    /// lengths (code 3 otherwise); the pairs go through the same sorted-insert
    /// helper as the input side (m-z §16.4).
    #[allow(clippy::too_many_arguments)]
    pub fn add_variable_radius_edge_set(
        comp: &mut Component,
        feature: FeatureId,
        tangent_edges: Vec<BlendEntity>,
        start_radius: &ValueInput,
        end_radius: &ValueInput,
        positions: &[ValueInput],
        radii: &[ValueInput],
        is_tangent_chain: bool,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        let mut input = FilletEdgeSetInput::new(FilletEdgeSetKind::VariableRadius);
        input.set_entities(tangent_edges);
        input.set_start_radius(Some(start_radius.clone()))?;
        input.set_end_radius(Some(end_radius.clone()))?;
        input.set_mid_radii(radii, positions)?;
        input.is_tangent_chain = is_tangent_chain;
        Self::push_built_set(comp, feature, input)
    }

    /// The common path of the four adds: the gate has run, the input is checked;
    /// this builds the set with its §24.6 parameters and pushes it onto the
    /// state. Returns the new set's index.
    fn push_built_set(
        comp: &mut Component,
        feature: FeatureId,
        input: FilletEdgeSetInput,
    ) -> Result<usize, FeatureError> {
        let set = build_edge_set(comp, feature, &input)?;
        let index = {
            let Some(state) = comp.fillet_state_mut(feature) else {
                return Err(FeatureError::InternalValidation("no fillet state"));
            };
            state.edge_sets.push(set);
            state.edge_sets.len() - 1
        };
        mark_recompute(comp, feature);
        Ok(index)
    }
}

// ---------------------------------------------------------------------------
// FilletEdgeSet mutators (§7.7, m-z §16.3): gated associated functions
// ---------------------------------------------------------------------------

impl FilletEdgeSet {
    /// Every parameter this set owns (freed with the set on `deleteMe`).
    fn all_param_ids(&self) -> Vec<ParamId> {
        let mut ids = Vec::new();
        ids.extend(
            [
                self.tangency_weight_param,
                self.radius_param,
                self.chord_length_param,
                self.offset_one_param,
                self.offset_two_param,
                self.start_radius_param,
                self.end_radius_param,
            ]
            .into_iter()
            .flatten(),
        );
        ids.extend(self.mid_radius_params.iter().copied());
        ids.extend(self.mid_position_params.iter().copied());
        ids
    }

    /// §7.7 `deleteMe` **[RB]**: removes the set at `index` from the fillet.
    ///
    /// The checks run in this order, each code 3: the set belongs to a rule
    /// fillet; the roll-back gate; the fillet would be left with no set (it must
    /// keep at least one); the index names no set. On success the surviving sets
    /// keep their parameters (ids, names and values) and the deleted set's
    /// parameters are freed (names stay burned, U-GEN4).
    pub fn delete_me(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
    ) -> Result<bool, FeatureError> {
        if comp
            .fillet_state(feature)
            .is_some_and(|s| s.fillet_feature_type == FilletFeatureTypes::RuleFilletFeatureType)
        {
            return Err(FeatureError::RequestFailed(
                "the edge set of a rule fillet cannot be deleted",
            ));
        }
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.edge_sets.len() < 2 {
            return Err(FeatureError::RequestFailed(
                "the fillet must keep at least one edge set",
            ));
        }
        if index >= state.edge_sets.len() {
            return Err(FeatureError::RequestFailed(
                "the edge-set index names no edge set",
            ));
        }
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let set = state.edge_sets.remove(index);
        free_params(comp, feature, &set.all_param_ids());
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// §7.7 `edges` (set **[RB]**).
    pub fn set_edges(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        entities: Vec<BlendEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.entities = entities;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §7.7 `continuity` (set **[RB]**): Tangent or Curvature, code 3 otherwise.
    pub fn set_continuity(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        value: SurfaceContinuityTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.apply_continuity(value)?;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §7.7 `isTangentChain` (set **[RB]**).
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.apply_is_tangent_chain(value);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §7.7 `isFlipped` (set **[RB]**, asymmetric only — the flag exists on every
    /// kind's record but only reads meaningfully on an asymmetric set).
    pub fn set_is_flipped(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        set.apply_is_flipped(value);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// m-z §16.3 `addMidPosition(position, radius)` **[RB]** (variable-radius
    /// sets only): null position or radius fails code 3; the gate runs; an index
    /// past the edge-set list or a non-variable set fails code 2 (the edge-set
    /// lookup); the pair is stored by the sorted-insert helper (the
    /// settled off-by-one); **no range or duplicate check** at the API layer.
    ///
    /// The parameters follow the sorted lists by position: a new `MidRadius` and
    /// `MidParams` are appended after the feature's other parameters, and every
    /// mid parameter is then rewritten from the sorted lists, so the appended
    /// pair holds whichever point sorts last.
    pub fn add_mid_position(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        position: Option<ValueInput>,
        radius: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // Null checks first (§16.3: a null position or a null radius fails code 3).
        let Some(position) = position else {
            return Err(FeatureError::NullArgument("position"));
        };
        let Some(radius) = radius else {
            return Err(FeatureError::NullArgument("radius"));
        };
        // The rollTo gate (§16.3).
        comp.rollback_state(feature).check()?;
        // The helper lookup: index past the list or a non-variable set → code 2.
        let Some(state) = comp.fillet_state(feature) else {
            return Err(FeatureError::InternalValidation("no fillet state"));
        };
        let Some(set) = state.edge_sets.get(index) else {
            return Err(FeatureError::InternalValidation(
                "edge-set index past the edge-set list",
            ));
        };
        if set.kind != FilletEdgeSetKind::VariableRadius {
            return Err(FeatureError::InternalValidation(
                "the edge set is not variable-radius",
            ));
        }
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::InternalValidation("no fillet state"));
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::InternalValidation(
                "edge-set index past the edge-set list",
            ));
        };
        // The sorted insert with the shared helper: a string position raises the
        // code-100 record and orders as -1.0 (m-z §16.4).
        sorted_insert_mid(&mut set.mid_positions, &mut set.mid_radii, position, radius);
        let mut set = set.clone();
        if set.tangency_weight_param.is_some() {
            resize_mid_params(comp, feature, &mut set);
            rewrite_mid_values(comp, &set);
        }
        if let Some(stored) = comp
            .fillet_state_mut(feature)
            .and_then(|state| state.edge_sets.get_mut(index))
        {
            *stored = set;
        }
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// m-z §16.3 `deleteMidPosition(positionIndex)` **[RB]**: the index is 0-based
    /// in order along the edge. The point leaves the sorted lists; the last
    /// `MidRadius` and the last `MidParams` are freed and the remaining mid
    /// parameters are rewritten from the lists by position.
    pub fn delete_mid_position(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        position_index: usize,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(set) = state.edge_sets.get_mut(index) else {
            return Err(FeatureError::BadIndex);
        };
        if position_index >= set.mid_positions.len() {
            return Err(FeatureError::BadIndex);
        }
        set.mid_positions.remove(position_index);
        set.mid_radii.remove(position_index);
        let mut set = set.clone();
        if set.tangency_weight_param.is_some() {
            resize_mid_params(comp, feature, &mut set);
            rewrite_mid_values(comp, &set);
        }
        if let Some(stored) = comp
            .fillet_state_mut(feature)
            .and_then(|state| state.edge_sets.get_mut(index))
        {
            *stored = set;
        }
        mark_recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// RuleFilletSettings setters (m-z §9.6): gated associated functions
// ---------------------------------------------------------------------------

impl RuleFilletState {
    /// m-z §9.6 `setToConstantRadius(radius)` **[RB]**: makes the fillet
    /// constant-radius and discards any asymmetric data. Null radius fails code 3.
    pub fn set_to_constant_radius(
        comp: &mut Component,
        feature: FeatureId,
        radius: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(radius) = radius else {
            return Err(FeatureError::NullArgument("radius"));
        };
        let Some(mut rule) = Self::rule_mut(comp, feature)?.cloned() else {
            return Ok(false);
        };
        apply_rule_values(comp, feature, &mut rule, Some(&radius), None);
        Self::store_rule(comp, feature, rule);
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// m-z §9.6 `setToAsymmetric(offsetOne, offsetTwo)` **[RB]**: makes the fillet
    /// asymmetric and discards the radius. Null offsets fail code 3.
    pub fn set_to_asymmetric(
        comp: &mut Component,
        feature: FeatureId,
        offset_one: Option<ValueInput>,
        offset_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let (Some(o1), Some(o2)) = (offset_one, offset_two) else {
            return Err(FeatureError::NullArgument("offsetOne"));
        };
        let Some(mut rule) = Self::rule_mut(comp, feature)?.cloned() else {
            return Ok(false);
        };
        apply_rule_values(comp, feature, &mut rule, None, Some((&o1, &o2)));
        Self::store_rule(comp, feature, rule);
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// m-z §9.6 `topologyType` (set **[RB]**): the typed enum covers exactly the
    /// accepted values 0, 1, 2 (the raw setter rejects others with
    /// code 3 — [`RuleFilletTopologyTypes::from_api_value`] reports that).
    pub fn set_topology_type(
        comp: &mut Component,
        feature: FeatureId,
        value: RuleFilletTopologyTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(rule) = Self::rule_mut(comp, feature)? else {
            return Ok(());
        };
        rule.topology_type = value;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// m-z §9.6 `setByAllEdges(facesOrFeatures)` **[RB]**: switches `ruleType` to
    /// AllEdges (the header states no rollTo requirement, but the gate runs).
    pub fn set_by_all_edges(
        comp: &mut Component,
        feature: FeatureId,
        faces_or_features: Vec<BlendEntity>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(rule) = Self::rule_mut(comp, feature)? else {
            return Ok(false);
        };
        rule.faces_or_features = faces_or_features;
        rule.rule_type = RuleFilletRuleTypes::AllEdgesRuleFilletRuleType;
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// m-z §9.6 `setByBetweenFacesOrFeatures(one, two)` **[RB]**: switches
    /// `ruleType` to BetweenFacesOrFeatures.
    pub fn set_by_between_faces_or_features(
        comp: &mut Component,
        feature: FeatureId,
        one: Vec<BlendEntity>,
        two: Vec<BlendEntity>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(rule) = Self::rule_mut(comp, feature)? else {
            return Ok(false);
        };
        rule.faces_or_features_one = one;
        rule.faces_or_features_two = two;
        rule.rule_type = RuleFilletRuleTypes::BetweenFacesOrFeaturesRuleFilletRuleType;
        mark_recompute(comp, feature);
        Ok(true)
    }

    /// Stores an edited rule state back on the feature.
    fn store_rule(comp: &mut Component, feature: FeatureId, rule: RuleFilletState) {
        if let Some(state) = comp.fillet_state_mut(feature) {
            state.rule = Some(rule);
        }
    }

    /// The rule state of a rule fillet, when the feature is one. The settings
    /// object only exists on rule fillets, so a missing rule state is an internal
    /// sanity failure (code 2, unreachable from valid API use, §24.7).
    fn rule_mut(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<Option<&mut RuleFilletState>, FeatureError> {
        let Some(state) = comp.fillet_state_mut(feature) else {
            return Err(FeatureError::InternalValidation("no fillet state"));
        };
        if state.fillet_feature_type != FilletFeatureTypes::RuleFilletFeatureType {
            return Err(FeatureError::InternalValidation(
                "the settings object exists on rule fillets only",
            ));
        }
        Ok(state.rule.as_mut())
    }
}

// ---------------------------------------------------------------------------
// FilletFeature (§7.5): the typed handle
// ---------------------------------------------------------------------------

/// The input [`FilletFeature::convert`] accepts (§7.5): one of the three
/// `create*Input` products. A null input fails code 3 (§24.7) — the reference
/// form cannot carry null.
#[derive(Clone, Copy, Debug)]
pub enum FilletConvertInput<'a> {
    /// A [`FilletFeatureInput`] (type [`FilletFeatureTypes::FilletFeatureType`]).
    Fillet(&'a FilletFeatureInput),
    /// A [`RuleFilletFeatureInput`].
    Rule(&'a RuleFilletFeatureInput),
    /// A [`FullRoundFilletFeatureInput`].
    FullRound(&'a FullRoundFilletFeatureInput),
}

/// `FilletFeature` (§7.5): the typed view of one live fillet feature. Getters
/// return `None` when the feature carries no fillet state (a direct design, the
/// state pattern of §6.3); mutators are associated functions taking
/// `&mut Component` (the hole pattern), each running the roll-back gate first
/// where §7.5 marks it **[RB]**.
#[derive(Clone, Copy, Debug)]
pub struct FilletFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> FilletFeature<'a> {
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

    /// The stored fillet state, when the feature is a live fillet.
    #[must_use]
    pub fn state(&self) -> Option<&'a FilletState> {
        self.comp.fillet_state(self.feature)
    }

    /// §7.5 `filletFeatureType`.
    #[must_use]
    pub fn fillet_feature_type(&self) -> Option<FilletFeatureTypes> {
        self.state().map(|s| s.fillet_feature_type())
    }

    /// §7.5 `edgeSets` (§7.6).
    #[must_use]
    pub fn edge_sets(&self) -> Option<FilletEdgeSets<'a>> {
        self.state()?;
        Some(FilletEdgeSets::new(self.comp, self.feature))
    }

    /// §7.5 `isRollingBallCorner`.
    #[must_use]
    pub fn is_rolling_ball_corner(&self) -> Option<bool> {
        self.state().map(|s| s.is_rolling_ball_corner())
    }

    /// §7.5 `isRollingBallCorner` (set **[RB]**). An asymmetric fillet fails with
    /// code 3 (§24.7): asymmetric edge sets always use setback and ignore the flag.
    pub fn set_is_rolling_ball_corner(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let asymmetric = comp.fillet_state(feature).is_some_and(|state| {
            state
                .edge_sets
                .iter()
                .any(|set| set.kind() == FilletEdgeSetKind::Asymmetric)
        });
        if asymmetric {
            return Err(FeatureError::InvalidArgument("isRollingBallCorner"));
        }
        if let Some(state) = comp.fillet_state_mut(feature) {
            state.is_rolling_ball_corner = value;
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §7.5 retired `isG2` (**RETIRED**, still works; U-FI1): a plain fillet
    /// reports the stored legacy flag (false after add); a fillet kind without
    /// the flag fails code 3 (§24.7).
    pub fn is_g2(&self) -> Result<bool, FeatureError> {
        let Some(state) = self.comp.fillet_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.fillet_feature_type() != FilletFeatureTypes::FilletFeatureType {
            return Err(FeatureError::InvalidArgument("isG2"));
        }
        Ok(state.legacy_is_g2())
    }

    /// §7.5 retired `isG2` (set **[RB]**, **RETIRED**, still works).
    pub fn set_is_g2(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if !Self::has_legacy_flags(comp, feature)? {
            return Err(FeatureError::InvalidArgument("isG2"));
        }
        if let Some(state) = comp.fillet_state_mut(feature) {
            state.legacy_is_g2 = value;
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// §7.5 retired `isTangentChain` (**RETIRED**, still works; U-FI1): a plain
    /// fillet reports the stored legacy flag (true after add); a fillet kind
    /// without the flag fails code 3 (§24.7).
    pub fn is_tangent_chain(&self) -> Result<bool, FeatureError> {
        let Some(state) = self.comp.fillet_state(self.feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state.fillet_feature_type() != FilletFeatureTypes::FilletFeatureType {
            return Err(FeatureError::InvalidArgument("isTangentChain"));
        }
        Ok(state.legacy_is_tangent_chain())
    }

    /// §7.5 retired `isTangentChain` (set **[RB]**, **RETIRED**, still works).
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if !Self::has_legacy_flags(comp, feature)? {
            return Err(FeatureError::InvalidArgument("isTangentChain"));
        }
        if let Some(state) = comp.fillet_state_mut(feature) {
            state.legacy_is_tangent_chain = value;
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// The legacy-flag check shared by the retired setters: a plain fillet has
    /// the flags; a fillet kind without them fails (§24.7).
    fn has_legacy_flags(comp: &Component, feature: FeatureId) -> Result<bool, FeatureError> {
        let Some(state) = comp.fillet_state(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        Ok(state.fillet_feature_type() == FilletFeatureTypes::FilletFeatureType)
    }

    /// §7.5 `fullRoundFilletFaceSets` (§7.8): null unless the type is full round.
    #[must_use]
    pub fn full_round_fillet_face_sets(&self) -> Option<&'a FullRoundFilletFaceSets> {
        self.state()
            .filter(|s| s.fillet_feature_type() == FilletFeatureTypes::FullRoundFilletFeatureType)
            .map(|s| s.face_sets())
    }

    /// §7.5 `ruleFilletSettings` (m-z §9.6): null unless the type is rule.
    #[must_use]
    pub fn rule_fillet_settings(&self) -> Option<&'a RuleFilletState> {
        self.state().and_then(|s| s.rule())
    }

    /// §7.5 `convert(input)` **[RB]**: changes the fillet type in place. The
    /// timeline position, the name and the token resolution survive conversion
    /// (U-FI5) — the stored state is replaced on the same feature slot, so every
    /// feature-level identity is untouched.
    ///
    /// The checks, each code 3: the roll-back gate; a plain input with no edge
    /// sets, a rule input that fails the rule checks or a full-round input with
    /// no face sets (the edit fails and nothing changes). The parameters are
    /// diffed: a new edge set that matches an old one by kind and entities keeps
    /// its parameter ids (updated in place), the parameters of every unmatched
    /// old set are freed, and every unmatched new set gets fresh parameters in
    /// role order. A full-round fillet owns no parameters; a full-round convert
    /// writes rolling-ball corners.
    pub fn convert(
        comp: &mut Component,
        feature: FeatureId,
        input: FilletConvertInput<'_>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        match input {
            FilletConvertInput::Fillet(input) if input.edge_set_inputs().count() == 0 => {
                return Err(FeatureError::RequestFailed(
                    "the fillet input has no edge sets",
                ));
            }
            FilletConvertInput::Rule(input) => check_rule_input(input)?,
            FilletConvertInput::FullRound(input) if input.face_sets().count() == 0 => {
                return Err(FeatureError::RequestFailed(
                    "the full-round fillet input has no face sets",
                ));
            }
            _ => {}
        }
        let Some(previous) = comp.fillet_state(feature).cloned() else {
            return Err(FeatureError::EmptySlot);
        };
        let old_rule = previous.rule.clone();
        let state = match input {
            FilletConvertInput::Fillet(input) => {
                let mut state = FilletState::new(
                    FilletFeatureTypes::FilletFeatureType,
                    input.is_rolling_ball_corner(),
                );
                state.edge_sets = rebuild_edge_sets(
                    comp,
                    feature,
                    previous.edge_sets,
                    input.edge_set_inputs().as_slice(),
                )?;
                if let Some(rule) = &old_rule {
                    free_params(comp, feature, &rule.param_ids());
                }
                state
            }
            FilletConvertInput::Rule(input) => {
                let old_sets: Vec<ParamId> = previous
                    .edge_sets
                    .iter()
                    .flat_map(FilletEdgeSet::all_param_ids)
                    .collect();
                free_params(comp, feature, &old_sets);
                let mut state = FilletState::new(
                    FilletFeatureTypes::RuleFilletFeatureType,
                    input.is_rolling_ball_corner(),
                );
                let mut rule = RuleFilletState::from_input(input);
                if let Some(old) = &old_rule {
                    rule.radius = old.radius;
                    rule.offset_one = old.offset_one;
                    rule.offset_two = old.offset_two;
                }
                apply_rule_values(
                    comp,
                    feature,
                    &mut rule,
                    input.radius.as_ref(),
                    input.offset_one.as_ref().zip(input.offset_two.as_ref()),
                );
                state.rule = Some(rule);
                state
            }
            FilletConvertInput::FullRound(input) => {
                let mut old: Vec<ParamId> = previous
                    .edge_sets
                    .iter()
                    .flat_map(FilletEdgeSet::all_param_ids)
                    .collect();
                if let Some(rule) = &old_rule {
                    old.extend(rule.param_ids());
                }
                free_params(comp, feature, &old);
                let mut state =
                    FilletState::new(FilletFeatureTypes::FullRoundFilletFeatureType, true);
                state.face_sets = input.face_sets().clone();
                state
            }
        };
        comp.set_fillet_state(feature, state);
        mark_recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// FilletFeatures (§7.1): the typed collection
// ---------------------------------------------------------------------------

/// `FilletFeatures` (§7.1): the typed collection of fillet features. Enumeration
/// includes all three fillet types (U-GEN1: creation order); `Features.ruleFilletFeatures`
/// is retired (m-z §9.6). Creation is through the three `add*` associated
/// functions taking `&mut Component` (the hole pattern).
#[derive(Clone, Copy, Debug)]
pub struct FilletFeatures<'a> {
    comp: &'a Component,
}

impl<'a> FilletFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The fillet features in creation order (all three types, §7.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Fillet)
            .map(Feature::id)
            .collect()
    }

    /// `item(i)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<FilletFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(FilletFeature::new(self.comp, id))
    }

    /// `count`: the live fillet features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<FilletFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(FilletFeature::new(self.comp, id))
    }

    /// §7.1 `createInput()`: an empty [`FilletFeatureInput`]; add edge sets
    /// through [`FilletFeatureInput::edge_set_inputs`].
    pub fn create_input() -> FilletFeatureInput {
        FilletFeatureInput::new()
    }

    /// §7.1 `createFullRoundFilletInput()`.
    pub fn create_full_round_fillet_input() -> FullRoundFilletFeatureInput {
        FullRoundFilletFeatureInput::new()
    }

    /// §7.1 `createRuleFilletInput()` (m-z §9.6: it only constructs it).
    pub fn create_rule_fillet_input() -> RuleFilletFeatureInput {
        RuleFilletFeatureInput::new()
    }

    /// §7.1 `add(input)`: creates the type-0 fillet. No edge sets gives code 3
    /// (D). The creation routine is [`add_fillet`]; failed calls are recorded
    /// into the last-error sink (§24).
    pub fn add(
        comp: &mut Component,
        input: &FilletFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_fillet(comp, input)
    }

    /// §7.1 `addFullRoundFillet(input)`: creates the full-round fillet.
    pub fn add_full_round_fillet(
        comp: &mut Component,
        input: &FullRoundFilletFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_full_round_fillet(comp, input)
    }

    /// §7.1 `addRuleFillet(input)`: creates the rule fillet.
    pub fn add_rule_fillet(
        comp: &mut Component,
        input: &RuleFilletFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_rule_fillet(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routines (§7.1, §24.7)
// ---------------------------------------------------------------------------

/// `FilletFeatures::add(input)` (§7.1): creates the type-0 fillet. The failed
/// calls are recorded into the last-error sink (§24) before they are returned.
pub fn add_fillet(
    comp: &mut Component,
    input: &FilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_fillet(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The type-0 creation checks and the feature creation (§7.1, §7.4, §24.7). A
/// null input fails code 3 (§24.7) — the reference form cannot carry null.
fn create_fillet(
    comp: &mut Component,
    input: &FilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // §7.1: no sets gives code 3 (D).
    if input.edge_set_inputs().count() == 0 {
        return Err(FeatureError::RequestFailed(
            "the fillet input has no edge sets",
        ));
    }
    // The §7.4 add-time checks on every set, before the feature exists: a failed
    // add leaves no feature behind.
    for set_input in input.edge_set_inputs().as_slice() {
        check_edge_set_at_add(set_input)?;
    }
    // The request executes: the fillet class creates no class-level parameters
    // (§24.6: Fillet's initial roles are empty; the roles belong to the edge sets).
    let id = comp.add_feature_with_roles(FeatureClass::Fillet, &[]);
    // Build the edge sets with their §24.6 parameters.
    let mut edge_sets = Vec::new();
    for set_input in input.edge_set_inputs().as_slice() {
        edge_sets.push(build_edge_set(comp, id, set_input)?);
    }
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        let mut state = FilletState::new(
            FilletFeatureTypes::FilletFeatureType,
            input.is_rolling_ball_corner(),
        );
        state.edge_sets = edge_sets;
        comp.set_fillet_state(id, state);
    }
    Ok(id)
}

/// `FilletFeatures::addFullRoundFillet(input)` (§7.1, §7.8): creates the
/// full-round fillet. An input with no face sets fails with code 3, and every
/// face set passes [`check_full_round_face_set`] again; a failure creates no
/// feature. A full-round fillet owns no parameters and uses rolling-ball
/// corners.
pub fn add_full_round_fillet(
    comp: &mut Component,
    input: &FullRoundFilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_full_round_fillet(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

fn create_full_round_fillet(
    comp: &mut Component,
    input: &FullRoundFilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if input.face_sets().count() == 0 {
        return Err(FeatureError::RequestFailed(
            "the full-round fillet input has no face sets",
        ));
    }
    for set in &input.face_sets().face_sets {
        check_full_round_face_set(
            comp,
            set.center_face,
            &set.side_one_faces,
            &set.side_two_faces,
            set.are_automatic_side_faces,
        )?;
    }
    let id = comp.add_feature_with_roles(FeatureClass::Fillet, &[]);
    if comp.is_parametric_component() {
        let mut state = FilletState::new(FilletFeatureTypes::FullRoundFilletFeatureType, true);
        state.face_sets = input.face_sets().clone();
        comp.set_fillet_state(id, state);
    }
    Ok(id)
}

/// `FilletFeatures::addRuleFillet(input)` (§7.1, m-z §9.6): creates the rule
/// fillet. A direct-modeling design fails with code 3, then the input checks of
/// [`check_rule_input`] run. The fillet owns `Radius`, or `EdgeOffset1` then
/// `EdgeOffset2` when it has no radius.
pub fn add_rule_fillet(
    comp: &mut Component,
    input: &RuleFilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_rule_fillet(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

fn create_rule_fillet(
    comp: &mut Component,
    input: &RuleFilletFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "a rule fillet needs a parametric design",
        ));
    }
    check_rule_input(input)?;
    let id = comp.add_feature_with_roles(FeatureClass::Fillet, &[]);
    let mut state = FilletState::new(
        FilletFeatureTypes::RuleFilletFeatureType,
        input.is_rolling_ball_corner(),
    );
    let mut rule = RuleFilletState::from_input(input);
    apply_rule_values(
        comp,
        id,
        &mut rule,
        input.radius.as_ref(),
        input.offset_one.as_ref().zip(input.offset_two.as_ref()),
    );
    state.rule = Some(rule);
    comp.set_fillet_state(id, state);
    Ok(id)
}
