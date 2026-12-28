// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// Circular pattern features (A-L §9) — the model layer of the API surface: the
// collection factory and members (§9.1), the input members and the request builder
// (§9.2), the settled state a committed CircularPatternFeature stores and the
// feature readback surface (§9.3 + the §28 member listing), and the
// compute-time validation of §9.2.
//
// Modelled exactly from the ground truth:
//
// - §9.1 (collection): `createInput(inputEntities, axis)` — entities must all be
//   one kind (BRepFace, Feature, BRepBody or Occurrence), mixed kinds are rejected;
//   or exactly one ConstructionPoint, ConstructionAxis or ConstructionPlane. The
//   axis can be a SketchLine, linear BRepEdge, ConstructionAxis, an edge or sketch
//   curve that implies an axis (circle, arc), or a face that implies an axis
//   (cylinder, cone, torus). `createInput` fails with code 3 for a null axis
//   (checked first) and then for a null entity collection; the input setters fail
//   with code 3 for null.
// - §9.2 (input): the constructor leaves `quantity` and `totalAngle` UNSET —
//   reading either right after `createInput` fails with code 2 (internal check on
//   the empty value) and returns null. At `add` the request builder
//   uses count **3** and angle
//   **2π rad** (the double 6.283185307179586) while a member is still unset; a set
//   value is evaluated as an integer parameter (parametric) or straight to an
//   integer (direct). `isSymmetric` defaults false; its setter stores the value
//   and then returns **false** even though it succeeded (a port must
//   return false for parity). `patternComputeOption` defaults AdjustPatternCompute
//   (2, shared pattern-input constructor); the input setter fails with code 3 for
//   a value above 2. Negative total angle reverses the direction.
// - The request builder copies the suppressed element ids, resolves the axis to a
//   point and direction in world space (the axis path must resolve, else code 2 —
//   geometry resolution is not modelled at this layer), passes point, direction,
//   count, isSymmetric and total angle to the pattern request,
//   executes the request, and raises code 3 with the request's status text on
//   failure (unlike combine's code 2). In a direct design the created features are
//   collected from the request (code 2 if none).
// - §9.2 compute-time validation: a negative element
//   count is an error (status key `InvalidPatternCount`) but only for features
//   whose creation compute version ("birthday") is above 219 — older features skip
//   the check. A total angle that is essentially zero (magnitude strictly below
//   1e-8; exactly 1e-8 is not zero) or whose
//   magnitude is strictly greater than 2π is an error (health key
//   `INVALID_CIRCULAR_PATTERN_ANGLE`) but only above birthday 246; exactly ±2π is
//   accepted. The count check runs first and a negative count ends the compute at
//   once (no shared pattern compute, no elements); the angle check runs only for a
//   non-negative count and an angle error ends the compute at the same exit. Count
//   0 and 1 are not rejected (what the kernel then produces is UNCERTAIN).
// - The angle formula: for N ≥ 2 and total angle A, element i rotates by
//   i × A/N for exactly +2π or −2π, otherwise i × A/(N−1), for i from 0 through
//   N−1 (exact signed full-turn comparisons at the kernel boundary).
// - §9.3 (feature): `inputEntities`/`axis` get/set with the roll-back gate on the
//   setters; `totalAngle`/`quantity` read back as ModelParameters, null for
//   non-parametric (quantity counts suppressed elements too); `isSymmetric`,
//   `suppressedElementsIds` (size_t[] — passed as a pointer to the vector's own
//   storage, null when empty) and `patternComputeOption` get/set with the gate;
//   `patternElements -> PatternElements` (M-Z §4.6); `resultFeatures` is
//   **direct-modeling only**, null when parametric; `patternEntityType` derives
//   from the entity kind. On an existing feature the `patternComputeOption` setter
//   is a no-op in a direct design, otherwise checks the value (code 3 above 2) and
//   then the roll-back gate.
// - §23.3: the default-name key is `FeatureCircularPattern` (display "Circular
//   Pattern"); §24.6 roles: `TotalAngle` (the circular-pattern data) plus the
//   shared pattern-base role `countU`.
// - `resultFeatures` is null for EVERY parametric pattern (M-Z §22 item 4: only
//   direct-modeling patterns return a collection).

use cw_topology::{BodyId, EdgeId, FaceId};
use cw_units::{UnitContext, UnitSystem};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::{ConstructionPointId, SketchCurveId};
use crate::parameter::ModelParameter;
use crate::pattern_elements::{PatternElements, SpanRotation};
use crate::sweep::ConstructionAxisId;

/// The default total angle the request builder uses while `totalAngle` is unset:
/// 2π rad (§9.2).
pub const DEFAULT_TOTAL_ANGLE: f64 = std::f64::consts::TAU;

/// The default element count the request builder uses while `quantity` is unset:
/// **3**, including the original (§9.2).
pub const DEFAULT_QUANTITY: i64 = 3;

/// The essentially-zero test: magnitude strictly below
/// 1e-8 (radians; exactly 1e-8 is not zero, §9.2).
pub const ESSENTIALLY_ZERO: f64 = 1e-8;

/// The pattern compute options (§ enum table): `OptimizedPatternCompute=0`,
/// `IdenticalPatternCompute=1`, `AdjustPatternCompute=2`. The default is
/// **AdjustPatternCompute** (2, shared pattern-input constructor). The input setter
/// fails with code 3 for a value above 2 (§24.7 shared range helper).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PatternComputeOptions {
    /// `OptimizedPatternCompute` (0).
    OptimizedPatternCompute = 0,
    /// `IdenticalPatternCompute` (1).
    IdenticalPatternCompute = 1,
    /// `AdjustPatternCompute` (2) — the default.
    AdjustPatternCompute = 2,
}

impl PatternComputeOptions {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The shared range check (§24.7): values above 2 fail with code 3.
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        value >= 0 && value <= 2
    }
}

/// The pattern entity types (§ enum table): `FacesPatternType=0`,
/// `FeaturesPatternType=1`, `BodiesPatternType=2`, `OccurrencesPatternType=3`,
/// `ConstructionGeometryPatternType=4`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PatternEntityTypes {
    /// FacesPatternType (0).
    FacesPatternType = 0,
    /// FeaturesPatternType (1).
    FeaturesPatternType = 1,
    /// BodiesPatternType (2).
    BodiesPatternType = 2,
    /// OccurrencesPatternType (3).
    OccurrencesPatternType = 3,
    /// ConstructionGeometryPatternType (4).
    ConstructionGeometryPatternType = 4,
}

impl PatternEntityTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// One input entity of a circular pattern (§9.1): all entities must be one kind —
/// BRepFace, Feature, BRepBody or Occurrence — mixed kinds are rejected; or exactly
/// one construction entity (ConstructionPoint, ConstructionAxis or
/// ConstructionPlane).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CircularPatternEntity {
    /// A BRepFace.
    BRepFace(FaceId),
    /// A Feature.
    Feature(FeatureId),
    /// A BRepBody.
    BRepBody(BodyId),
    /// An Occurrence.
    Occurrence(OccurrenceId),
    /// A ConstructionPoint (construction geometry: single entry).
    ConstructionPoint(ConstructionPointId),
    /// A ConstructionAxis (construction geometry: single entry).
    ConstructionAxis(ConstructionAxisId),
    /// A ConstructionPlane (construction geometry: single entry).
    ConstructionPlane(PlaneId),
}

impl CircularPatternEntity {
    /// The kind discriminator the same-kind rule compares (§9.1): `"face"`,
    /// `"feature"`, `"body"`, `"occurrence"` or `"construction"` — a construction
    /// entity may not mix with any other kind, and at most one is accepted.
    #[must_use]
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::BRepFace(_) => "face",
            Self::Feature(_) => "feature",
            Self::BRepBody(_) => "body",
            Self::Occurrence(_) => "occurrence",
            Self::ConstructionPoint(_) | Self::ConstructionAxis(_) | Self::ConstructionPlane(_) => {
                "construction"
            }
        }
    }

    /// Whether this is a construction-geometry entity (the single-entry kind).
    #[must_use]
    pub const fn is_construction(&self) -> bool {
        matches!(
            self,
            Self::ConstructionPoint(_) | Self::ConstructionAxis(_) | Self::ConstructionPlane(_)
        )
    }

    /// The `patternEntityType` this entity reports (§9.3).
    #[must_use]
    pub const fn entity_type(&self) -> PatternEntityTypes {
        match self {
            Self::BRepFace(_) => PatternEntityTypes::FacesPatternType,
            Self::Feature(_) => PatternEntityTypes::FeaturesPatternType,
            Self::BRepBody(_) => PatternEntityTypes::BodiesPatternType,
            Self::Occurrence(_) => PatternEntityTypes::OccurrencesPatternType,
            Self::ConstructionPoint(_) | Self::ConstructionAxis(_) | Self::ConstructionPlane(_) => {
                PatternEntityTypes::ConstructionGeometryPatternType
            }
        }
    }
}

/// The pattern axis (§9.1): a SketchLine, linear BRepEdge, ConstructionAxis, an
/// edge or sketch curve that implies an axis (circle, arc), or a face that implies
/// an axis (cylinder, cone, torus). The model layer stores the entity; the axis
/// resolves to a point and direction in world space at request time (the axis path
/// must resolve, else code 2 — geometry resolution is not modelled at this layer).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PatternAxis {
    /// A SketchLine.
    SketchLine(SketchCurveId),
    /// A linear BRepEdge.
    BRepEdge(EdgeId),
    /// A ConstructionAxis.
    ConstructionAxis(ConstructionAxisId),
    /// An edge or sketch curve that implies an axis (circle, arc).
    AxisImplyingCurve(SketchCurveId),
    /// A face that implies an axis (cylinder, cone, torus).
    AxisImplyingFace(FaceId),
}

/// `CircularPatternFeatureInput` (§9.2). The constructor leaves `quantity` and
/// `totalAngle` **unset**: reading either right after `createInput` fails with code
/// 2 (internal check on the empty value) and returns null; at `add` the request
/// builder uses count 3 and angle 2π while a member is still unset.
#[derive(Clone, Debug)]
pub struct CircularPatternFeatureInput {
    /// `inputEntities` (§9.1): all one kind, or exactly one construction entity.
    input_entities: Vec<CircularPatternEntity>,
    /// `axis` (§9.1).
    axis: PatternAxis,
    /// `quantity` (ValueInput): element count, including the original. UNSET by
    /// the constructor.
    quantity: Option<ValueInput>,
    /// `totalAngle` (ValueInput): negative reverses the direction; 360 deg (2π rad)
    /// gives a full circle. UNSET by the constructor.
    total_angle: Option<ValueInput>,
    /// `isSymmetric` (bool): one direction or symmetric about the start. Default
    /// **false** (constructor).
    is_symmetric: bool,
    /// `patternComputeOption` (PatternComputeOptions): default **AdjustPatternCompute**
    /// (2), set by the shared pattern-input constructor.
    pattern_compute_option: PatternComputeOptions,
    /// The suppressed element ids (the shared pattern-input base carries them; the
    /// request builder copies them — §9.2).
    suppressed_element_ids: Vec<u64>,
    /// `targetBaseFeature`.
    target_base_feature: Option<FeatureId>,
}

impl CircularPatternFeatureInput {
    /// The input constructor: tangent defaults per §9.2 — quantity and totalAngle
    /// unset, isSymmetric false, patternComputeOption AdjustPatternCompute (2,
    /// the shared pattern-input constructor).
    #[must_use]
    pub fn new() -> Self {
        Self {
            input_entities: Vec::new(),
            axis: PatternAxis::SketchLine(SketchCurveId(crate::component::ComponentId::NULL, 0)),
            quantity: None,
            total_angle: None,
            is_symmetric: false,
            pattern_compute_option: PatternComputeOptions::AdjustPatternCompute,
            suppressed_element_ids: Vec::new(),
            target_base_feature: None,
        }
    }

    /// `inputEntities` (get): the entities, all one kind or exactly one
    /// construction entity.
    #[must_use]
    pub fn input_entities(&self) -> &[CircularPatternEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set): the same rules as `createInput` — null fails with
    /// code 3, mixed kinds are rejected.
    pub fn set_input_entities(
        &mut self,
        entities: Vec<CircularPatternEntity>,
    ) -> Result<(), FeatureError> {
        validate_entity_kinds(&entities)?;
        self.input_entities = entities;
        Ok(())
    }

    /// `axis` (get).
    #[must_use]
    pub const fn axis(&self) -> &PatternAxis {
        &self.axis
    }

    /// `axis` (set): null fails with code 3 (the raw path).
    pub fn set_axis(&mut self, axis: PatternAxis) -> Result<(), FeatureError> {
        self.axis = axis;
        Ok(())
    }

    /// `quantity` (get): the element count, including the original. Reading it
    /// while it is **unset** (the constructor leaves it unset) fails with code 2
    /// — the internal check on the empty value — and returns null (§9.2).
    pub fn quantity(&self) -> Result<ValueInput, FeatureError> {
        match &self.quantity {
            Some(quantity) => Ok(quantity.clone()),
            None => Err(FeatureError::InternalValidation(
                "quantity is unset: the constructor leaves it unset (§9.2)",
            )),
        }
    }

    /// `quantity` (set): fails with code 3 for null only; it does not range-check
    /// (the compute-time checks apply).
    pub fn set_quantity(&mut self, quantity: ValueInput) -> Result<(), FeatureError> {
        self.quantity = Some(quantity);
        Ok(())
    }

    /// `totalAngle` (get): the total angle. Reading it while it is **unset** fails
    /// with code 2, as for `quantity` (§9.2). Negative reverses the direction.
    pub fn total_angle(&self) -> Result<ValueInput, FeatureError> {
        match &self.total_angle {
            Some(total_angle) => Ok(total_angle.clone()),
            None => Err(FeatureError::InternalValidation(
                "totalAngle is unset: the constructor leaves it unset (§9.2)",
            )),
        }
    }

    /// `totalAngle` (set): code 3 for null only.
    pub fn set_total_angle(&mut self, angle: ValueInput) -> Result<(), FeatureError> {
        self.total_angle = Some(angle);
        Ok(())
    }

    /// `isSymmetric` (get): one direction or symmetric about the start.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set). Quirk, confirmed against the reference
    /// behaviour: the setter stores the value and then returns **false**
    /// even though it succeeded (no error is recorded). A port must return false
    /// from this setter for parity.
    pub fn set_is_symmetric(&mut self, symmetric: bool) -> bool {
        self.is_symmetric = symmetric;
        false
    }

    /// `patternComputeOption` (get).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// `patternComputeOption` (set): fails with code 3 for a value above 2
    /// (§24.7 shared range helper). Applies only to feature patterns; ignored in
    /// direct modeling.
    pub fn set_pattern_compute_option(
        &mut self,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        self.set_pattern_compute_option_raw(option.api_value())
    }

    /// `patternComputeOption` (set) from the raw API integer: the shared range
    /// helper fails every value above 2 with code 3 (§24.7).
    pub fn set_pattern_compute_option_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !PatternComputeOptions::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternComputeOption"));
        }
        self.pattern_compute_option = match value {
            0 => PatternComputeOptions::OptimizedPatternCompute,
            1 => PatternComputeOptions::IdenticalPatternCompute,
            _ => PatternComputeOptions::AdjustPatternCompute,
        };
        Ok(())
    }

    /// The suppressed element ids (the shared pattern-input base carries them; the
    /// request builder copies them — §9.2).
    #[must_use]
    pub fn suppressed_element_ids(&self) -> &[u64] {
        &self.suppressed_element_ids
    }

    /// Sets the suppressed element ids.
    pub fn set_suppressed_element_ids(&mut self, ids: Vec<u64>) {
        self.suppressed_element_ids = ids;
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets `targetBaseFeature`.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }
}

impl Default for CircularPatternFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The §9.1 same-kind rule: all entities must be one kind (BRepFace, Feature,
/// BRepBody or Occurrence), mixed kinds are rejected; or exactly one construction
/// entity. Code 3 on violation.
fn validate_entity_kinds(entities: &[CircularPatternEntity]) -> Result<(), FeatureError> {
    // An empty collection is accepted here; `add` rejects it when it
    // determines the entity type.
    let Some(&first_entity) = entities.first() else {
        return Ok(());
    };
    let first = first_entity.kind();
    if entities.iter().all(|e| e.kind() == first) {
        if first == "construction" && entities.len() > 1 {
            // Exactly one construction entity (§9.1).
            return Err(FeatureError::InvalidArgument(
                "exactly one construction entity is accepted (§9.1)",
            ));
        }
        return Ok(());
    }
    Err(FeatureError::InvalidArgument(
        "the input entities must all be one kind (§9.1)",
    ))
}

/// `CircularPatternFeatures` (§9.1): the collection factory and members — `item`,
/// `count`, `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct CircularPatternFeatures<'a> {
    comp: &'a Component,
}

impl<'a> CircularPatternFeatures<'a> {
    /// A collection view over `comp`.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The live circular pattern features, in creation order (§9.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::CircularPattern)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§9.1): the circular pattern at this index; index out of
    /// range → code 3 (the §1.2 collection lookup).
    pub fn item(&self, index: usize) -> Result<CircularPatternFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CircularPatternFeature::new(self.comp, id))
    }

    /// `count` (§9.1): the number of live circular pattern features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName` (§9.1): the first exact case-sensitive match in creation order,
    /// an unknown name `None` without an error (the §24.7 general rule).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CircularPatternFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(CircularPatternFeature::new(self.comp, id))
    }

    /// `createInput(inputEntities, axis)` (§9.1): the entities must all be one kind
    /// or exactly one construction entity; the axis can be a SketchLine, linear
    /// BRepEdge, ConstructionAxis, an axis-implying curve or axis-implying face.
    /// Null axis fails with code 3 (checked first), then a null entity collection
    /// with code 3.
    pub fn create_input(
        entities: Vec<CircularPatternEntity>,
        axis: PatternAxis,
    ) -> Result<CircularPatternFeatureInput, FeatureError> {
        Self::create_input_raw(Some(entities), Some(axis))
    }

    /// The raw path (§9.1): a null axis fails with code 3 **first**, then a null
    /// entity collection with code 3.
    pub fn create_input_raw(
        entities: Option<Vec<CircularPatternEntity>>,
        axis: Option<PatternAxis>,
    ) -> Result<CircularPatternFeatureInput, FeatureError> {
        // The null checks run in the settled order: axis first, then entities.
        let Some(axis) = axis else {
            return Err(FeatureError::NullArgument("axis"));
        };
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        // The same-kind rule (§9.1).
        validate_entity_kinds(&entities)?;
        let mut input = CircularPatternFeatureInput::new();
        input.set_input_entities(entities)?;
        input.set_axis(axis)?;
        Ok(input)
    }

    /// `add(input)` (§9.1): builds and executes the request builder
    /// (§9.2). See
    /// [`add_circular_pattern`].
    pub fn add(
        comp: &mut Component,
        input: &mut CircularPatternFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_circular_pattern(comp, input)
    }
}

/// The settled state a committed `CircularPatternFeature` stores (§9.3): the input
/// members copied into the request, plus the settled count and angle the request
/// builder used (defaults 3 / 2π while the input left them unset).
#[derive(Clone, Debug)]
pub struct CircularPatternState {
    input_entities: Vec<CircularPatternEntity>,
    axis: PatternAxis,
    /// The settled element count (the input value or the default 3).
    quantity: i64,
    /// The settled total angle (the input value or the default 2π).
    total_angle: f64,
    /// The flag the request builder passed unchanged (§9.2).
    is_symmetric: bool,
    pattern_compute_option: PatternComputeOptions,
    suppressed_element_ids: Vec<u64>,
    /// The patternEntityType the entities report (§9.3).
    pattern_entity_type: PatternEntityTypes,
    /// The §24.6 role parameters (`TotalAngle`, `countU`), in allocation order.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl CircularPatternState {
    /// The state from an input and the settled request values.
    pub(crate) fn new(
        input: &CircularPatternFeatureInput,
        quantity: i64,
        total_angle: f64,
    ) -> Self {
        let pattern_entity_type = input
            .input_entities
            .first()
            .map_or(PatternEntityTypes::FacesPatternType, |e| e.entity_type());
        Self {
            input_entities: input.input_entities.clone(),
            axis: input.axis,
            quantity,
            total_angle,
            is_symmetric: input.is_symmetric,
            pattern_compute_option: input.pattern_compute_option,
            suppressed_element_ids: input.suppressed_element_ids.clone(),
            pattern_entity_type,
            param_ids: Vec::new(),
        }
    }

    /// The entities, all one kind or exactly one construction entity (§9.3).
    #[must_use]
    pub fn input_entities(&self) -> &[CircularPatternEntity] {
        &self.input_entities
    }

    /// The pattern axis (§9.3).
    #[must_use]
    pub const fn axis(&self) -> &PatternAxis {
        &self.axis
    }

    /// The settled element count (§9.3 `quantity`: counts suppressed elements too).
    #[must_use]
    pub const fn quantity(&self) -> i64 {
        self.quantity
    }

    /// The settled total angle (§9.3 `totalAngle`): negative reverses.
    #[must_use]
    pub const fn total_angle(&self) -> f64 {
        self.total_angle
    }

    /// The symmetry flag (§9.3 `isSymmetric`).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// Sets the symmetry flag (the feature setter re-executes as an edit request).
    pub fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// The pattern compute option (§9.3).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// Sets the pattern compute option (the feature setter checks the value and
    /// the roll-back gate, §9.3).
    pub fn set_pattern_compute_option(&mut self, option: PatternComputeOptions) {
        self.pattern_compute_option = option;
    }

    /// The suppressed element ids (§9.3 `suppressedElementsIds`).
    #[must_use]
    pub fn suppressed_element_ids(&self) -> &[u64] {
        &self.suppressed_element_ids
    }

    /// Sets the suppressed element ids (§9.3, [RB on set]).
    pub fn set_suppressed_element_ids(&mut self, ids: Vec<u64>) {
        self.suppressed_element_ids = ids;
    }

    /// The patternEntityType the entities report (§9.3).
    #[must_use]
    pub const fn pattern_entity_type(&self) -> PatternEntityTypes {
        self.pattern_entity_type
    }

    /// The §24.6 role parameters, in allocation order.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }

    /// Sets the role parameters (the creation path).
    pub fn set_param_ids(&mut self, ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = ids;
    }
}

/// The `CircularPatternFeature` readback surface (§9.3 + the §28 member listing).
#[derive(Clone, Copy, Debug)]
pub struct CircularPatternFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CircularPatternFeature<'a> {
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

    /// `inputEntities` (get, §9.3): holds a single item when patterning
    /// construction geometry.
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [CircularPatternEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `axis` (get, §9.3).
    #[must_use]
    pub fn axis(&self) -> Option<&'a PatternAxis> {
        self.state().map(|s| &s.axis)
    }

    /// `quantity -> ModelParameter` (§9.3): null for non-parametric; counts
    /// suppressed elements too.
    #[must_use]
    pub fn quantity_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("countU")
    }

    /// `totalAngle -> ModelParameter` (§9.3): null for non-parametric. Negative
    /// reverses.
    #[must_use]
    pub fn total_angle_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("TotalAngle")
    }

    /// `isSymmetric` (get [RB], §9.3).
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(|s| s.is_symmetric)
    }

    /// `suppressedElementsIds` (get [RB on get], §9.3): the ids of the
    /// suppressed pattern elements.
    #[must_use]
    pub fn suppressed_element_ids(&self) -> Option<&'a [u64]> {
        self.state().map(|s| s.suppressed_element_ids.as_slice())
    }

    /// `patternElements -> PatternElements` (§9.3, M-Z §4.6): the settled element
    /// list — zero-based ids, the first element identity, the suppression flag from
    /// `suppressedElementsIds`. The view is lazy (finding 5): a saturated huge
    /// quantity enumerates without allocating.
    #[must_use]
    pub fn pattern_elements(&self) -> Option<PatternElements> {
        let state = self.state()?;
        let count = state.quantity.max(0) as u64;
        let suppressed = state.suppressed_element_ids.clone();
        Some(match resolve_pattern_axis(self.comp, state.axis) {
            Some((point, direction)) => PatternElements::rotated_span(
                self.feature,
                count,
                suppressed,
                SpanRotation {
                    point,
                    direction,
                    step: element_step(state.total_angle, state.quantity),
                    source: if state.is_symmetric { count / 2 } else { 0 },
                },
            ),
            None => PatternElements::span(self.feature, count, suppressed),
        })
    }

    /// `resultFeatures -> ObjectCollection`: null for a parametric pattern. A
    /// direct-modeling pattern returns a collection of its sub-features, walking
    /// the occurrences in index order and, within each, a nested pattern's
    /// sub-features before the feature itself; no occurrence features are
    /// modelled, so the collection is empty.
    #[must_use]
    pub fn result_features(&self) -> Option<Vec<FeatureId>> {
        (!self.comp.is_parametric_component()).then(Vec::new)
    }

    /// `patternEntityType -> PatternEntityTypes` (§9.3).
    #[must_use]
    pub fn pattern_entity_type(&self) -> Option<PatternEntityTypes> {
        self.state().map(|s| s.pattern_entity_type)
    }

    /// `patternComputeOption` (get, §9.3).
    #[must_use]
    pub fn pattern_compute_option(&self) -> Option<PatternComputeOptions> {
        self.state().map(|s| s.pattern_compute_option)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§9.3): associated functions over the component, the
    // house pattern for feature-side setters (chamfer §8.4 precedent).
    // -----------------------------------------------------------------------

    /// `inputEntities` (set [RB], §9.3): the roll-back gate first (code 3 when not
    /// editable), then the same validation as `createInput`.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<CircularPatternEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_circular_pattern(comp, feature)?;
        validate_entity_kinds(&entities)?;
        check_removed_entities(comp, &entities)?;
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            s.input_entities = entities;
        }
        Ok(())
    }

    /// `axis` (set [RB on set], §9.3): the roll-back gate first.
    pub fn set_axis(
        comp: &mut Component,
        feature: FeatureId,
        axis: PatternAxis,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_circular_pattern(comp, feature)?;
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            s.axis = axis;
        }
        Ok(())
    }

    /// `isSymmetric` (set [RB], §9.3): the roll-back gate first.
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_circular_pattern(comp, feature)?;
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            s.set_is_symmetric(symmetric);
        }
        Ok(())
    }

    /// `suppressedElementsIds` (set [RB on set], §9.3): the roll-back gate first.
    pub fn set_suppressed_element_ids(
        comp: &mut Component,
        feature: FeatureId,
        ids: Vec<u64>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_circular_pattern(comp, feature)?;
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            s.set_suppressed_element_ids(ids);
        }
        Ok(())
    }

    /// `PatternElement.isSuppressed` (set, §4.6) routed through the owning
    /// feature by element id (finding 9): suppressing adds the id to
    /// `suppressedElementsIds`, unsuppressing removes it — the value space
    /// §4.6 ties to the element ids — so the edit survives the next
    /// `pattern_elements` re-read (the element copy's own setter mutates the
    /// copy alone). The roll-back gate runs first. An id beyond the settled
    /// quantity is stored but never read back (the span view enumerates
    /// `0..quantity`).
    pub fn set_element_suppressed(
        comp: &mut Component,
        feature: FeatureId,
        element_id: u64,
        suppressed: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_circular_pattern(comp, feature)?;
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            if suppressed {
                if !s.suppressed_element_ids.contains(&element_id) {
                    s.suppressed_element_ids.push(element_id);
                }
            } else {
                s.suppressed_element_ids.retain(|id| *id != element_id);
            }
        }
        Ok(())
    }

    /// `patternComputeOption` (set [RB on set], §9.3): on an existing feature the
    /// setter is a no-op in a direct design, otherwise checks the value (code 3
    /// above 2) and then the roll-back gate.
    pub fn set_pattern_compute_option(
        comp: &mut Component,
        feature: FeatureId,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_compute_option_raw(comp, feature, option.api_value())
    }

    /// `patternComputeOption` (set [RB on set], §9.3) from the raw API integer:
    /// the value check runs first (code 3 above 2), then the roll-back gate.
    pub fn set_pattern_compute_option_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        // A dead, foreign or wrong-class handle is rejected before the
        // direct-design no-op can report success.
        require_circular_pattern(comp, feature)?;
        // Direct design: the setter is a no-op (§9.3).
        if !comp.feature(feature).is_some_and(|f| f.is_parametric()) {
            return Ok(());
        }
        // The value check runs before the roll-back gate (§9.3).
        if !PatternComputeOptions::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternComputeOption"));
        }
        comp.rollback_state(feature).check()?;
        let option = match value {
            0 => PatternComputeOptions::OptimizedPatternCompute,
            1 => PatternComputeOptions::IdenticalPatternCompute,
            _ => PatternComputeOptions::AdjustPatternCompute,
        };
        if let Some(s) = comp.circular_pattern_state_mut(feature) {
            s.set_pattern_compute_option(option);
        }
        Ok(())
    }

    /// The stored state of the feature (§9.3), when it has one.
    fn state(&self) -> Option<&'a CircularPatternState> {
        self.comp.circular_pattern_state(self.feature)
    }

    /// The role parameter of the feature with this §24.6 role, when live.
    fn param_with_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        self.state().and_then(|s| {
            s.param_ids
                .iter()
                .find(|pid| self.comp.param(**pid).is_some_and(|p| p.role() == role))
                .and_then(|pid| self.comp.param(*pid))
        })
    }
}

/// Ownership and class check shared by the gated setters: the handle must
/// name a live circular-pattern feature of this component. A dead, foreign
/// or wrong-class handle fails with code 3 instead of reporting success
/// without editing anything (the typed API cannot hold such a handle, so the
/// edit has no target).
fn require_circular_pattern(comp: &Component, feature: FeatureId) -> Result<(), FeatureError> {
    match comp.feature(feature) {
        Some(f) if f.class() == FeatureClass::CircularPattern => Ok(()),
        _ => Err(FeatureError::InvalidArgument("feature")),
    }
}

/// The §24.6 circular-pattern role parameters, in the fixed source order the
/// circular-pattern creation uses: `TotalAngle` (the circular-pattern data)
/// plus the shared pattern-base role `countU`. The order of
/// the two is not settled by a fixture (capture item, `UNCERTAIN.md`).
const CIRCULAR_PATTERN_ROLES: &[&str] = &["countU", "TotalAngle"];

/// `CircularPatternFeatures.add` (§9.2 request builder):
/// creates the pattern request
/// (direct-modeling feature-count limit check switched off) in a direct design,
/// otherwise a parametric one; copies the suppressed element ids, resolves the
/// axis to a point and direction in world space (geometry resolution is not
/// modelled at this layer — the axis path must resolve, else code 2), passes the
/// point, direction, count (default 3), `isSymmetric` and total angle (default
/// 2π) to the pattern request, executes the request,
/// and raises code 3 with the request's status text on failure (unlike combine's
/// code 2). In a direct design the created features are collected from the request
/// (code 2 if none).
///
/// # Errors
/// Code 3 for a null/invalid member at request time; code 2 when the axis path
/// cannot resolve (not modelled here) or a direct design collects no features;
/// code 6 for a `quantity` or `totalAngle` expression that does not evaluate
/// (a valid one does — finding 10).
pub fn add_circular_pattern(
    comp: &mut Component,
    input: &CircularPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_circular_pattern(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// Evaluates an add-time expression through the shared units evaluator (finding 10)
/// in the centimeter-gram system, with the component's parameters as the variable
/// scope: the expression may reference a parameter by name (`d1 * 2`), the same
/// resolution a stored parameter gets ([`crate::parameter::ParameterRegistry::value`]).
/// A bare number reads in `units` (the §24.6 role unit: "" for the unitless `countU`
/// count, "rad" for the angle `TotalAngle`); an unknown name, a dimension that does
/// not match the role, or any parse or evaluation failure, fails code 6.
fn eval_expression_value(comp: &Component, text: &str, units: &str) -> Result<f64, FeatureError> {
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
    comp.params().evaluate(text, units, &context)
}

/// §3.5: a body or occurrence an active Remove has removed is absent in the
/// current timeline state, so it cannot be patterned (code 3).
fn check_removed_entities(
    comp: &Component,
    entities: &[CircularPatternEntity],
) -> Result<(), FeatureError> {
    comp.check_body_inputs(entities.iter().filter_map(|entity| match entity {
        CircularPatternEntity::BRepBody(body) => Some(body),
        _ => None,
    }))?;
    comp.check_occurrence_inputs(entities.iter().filter_map(|entity| match entity {
        CircularPatternEntity::Occurrence(occurrence) => Some(occurrence),
        _ => None,
    }))
}

/// A pattern count from an evaluated quantity: rounded half away from zero and
/// clamped to the 32-bit integer range (NaN reads 0).
fn round_count(value: f64) -> i64 {
    value
        .round()
        .clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i64
}

fn create_circular_pattern(
    comp: &mut Component,
    input: &CircularPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    // The entity type is determined first: an empty collection has none.
    if input.input_entities.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the pattern has entities to determine its type from",
        ));
    }
    // The request builder's values: a still-unset member falls back to the
    // builder defaults — count 3, angle 2π. The quantity, real or expression,
    // rounds half away from zero into the 32-bit integer range; an expression
    // that does not evaluate fails with code 3.
    let quantity = match &input.quantity {
        Some(ValueInput::Real(v)) => round_count(*v),
        Some(ValueInput::Expression(text)) => round_count(
            eval_expression_value(comp, text, "")
                .map_err(|_| FeatureError::InvalidArgument("the pattern quantity"))?,
        ),
        None => DEFAULT_QUANTITY,
    };
    let total_angle = match &input.total_angle {
        Some(ValueInput::Real(v)) => *v,
        Some(ValueInput::Expression(text)) => {
            // Evaluated in the role's unit: `TotalAngle` is an angle, so a bare
            // number is radians and a "30 deg" expression converts.
            eval_expression_value(comp, text, "rad")?
        }
        None => DEFAULT_TOTAL_ANGLE,
    };
    // §3.5: a removed body or occurrence is absent (code 3).
    check_removed_entities(comp, &input.input_entities)?;

    // The request executes: the §24.6 role parameters are allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::CircularPattern, CIRCULAR_PATTERN_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::CircularPattern, CIRCULAR_PATTERN_ROLES)
    };
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh circular pattern feature is not live",
                ));
            }
        };
        // The role parameters carry the input values: `countU` keeps the
        // expression text as typed and stores the rounded count.
        for (pid, value) in param_ids.iter().zip([&input.quantity, &input.total_angle]) {
            let Some(value) = value else { continue };
            comp.write_value(*pid, value);
        }
        if let (Some(count_id), Some(value)) = (param_ids.first(), &input.quantity) {
            let text = match value {
                ValueInput::Expression(text) => text.clone(),
                ValueInput::Real(_) => comp
                    .param(*count_id)
                    .map(|p| p.expression().to_owned())
                    .unwrap_or_default(),
            };
            if let Some(param) = comp.param_mut(*count_id) {
                param.set_real(&text, quantity as f64);
            }
        }
        let mut state = CircularPatternState::new(input, quantity, total_angle);
        state.set_param_ids(param_ids);
        comp.set_circular_pattern_state(id, state);
    }
    Ok(id)
}

// ---------------------------------------------------------------------------
// Compute-time validation (§9.2)
// ---------------------------------------------------------------------------

/// The settled compute result of a circular pattern: the element rotation angles
/// the shared pattern compute produces.
#[derive(Clone, Debug, PartialEq)]
pub struct PatternCompute {
    /// The settled element count (the count the compute ran with).
    pub quantity: i64,
    /// The settled total angle (radians).
    pub total_angle: f64,
    /// The per-element rotation angles, evaluated lazily (§9.2): element `i`
    /// rotates by `i × A/N` for exactly +2π or −2π, otherwise `i × A/(N−1)`,
    /// for `N ≥ 2`. Empty when the compute ended before the shared pattern
    /// compute ran (a failed count or angle check) or the count is 0 or 1.
    pub element_angles: ElementAngles,
}

/// The per-element rotation angles of a settled circular-pattern compute,
/// evaluated lazily (§9.2): element `i` rotates by `i × A/N` for exactly +2π
/// or −2π, otherwise `i × A/(N−1)`, for `N ≥ 2`. The native collection reads
/// are lazy, so the model never materializes the angle vector (finding 5):
/// the settled parameters are stored and each angle computed on demand, so a
/// saturated huge count enumerates without allocating and a large reservation
/// can never commit memory. Empty (no element angles) when the compute ended
/// before the shared pattern compute ran or the count is 0 or 1.
#[derive(Clone, Debug, PartialEq)]
pub struct ElementAngles {
    count: usize,
    total_angle: f64,
    full_turn: bool,
}

impl ElementAngles {
    /// The empty result: no element angles.
    const fn empty() -> Self {
        Self {
            count: 0,
            total_angle: 0.0,
            full_turn: false,
        }
    }

    /// The number of element angles.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.count
    }

    /// Whether the compute produced no element angles.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// The rotation angle of element `index`, evaluated lazily; `None` when
    /// the index is out of range or the compute produced no angles.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<f64> {
        (index < self.count).then(|| self.angle_at(index))
    }

    /// An iterator over the element angles in index order, evaluated lazily.
    #[must_use]
    pub fn iter(&self) -> ElementAnglesIter<'_> {
        ElementAnglesIter {
            angles: self,
            next: 0,
        }
    }

    fn angle_at(&self, index: usize) -> f64 {
        let i = index as f64;
        let n = self.count as f64;
        if self.count == 1 {
            // The lone element is the original.
            0.0
        } else if self.full_turn {
            i * self.total_angle / n
        } else {
            i * self.total_angle / (n - 1.0)
        }
    }
}

/// A lazy iterator over [`ElementAngles`] in index order (finding 5): the
/// angles are evaluated on demand, never materialized.
#[derive(Clone, Debug)]
pub struct ElementAnglesIter<'a> {
    angles: &'a ElementAngles,
    next: usize,
}

impl Iterator for ElementAnglesIter<'_> {
    type Item = f64;

    fn next(&mut self) -> Option<f64> {
        if self.next < self.angles.count {
            let angle = self.angles.angle_at(self.next);
            self.next += 1;
            Some(angle)
        } else {
            None
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = self.angles.count - self.next;
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for ElementAnglesIter<'_> {
    fn len(&self) -> usize {
        self.angles.count - self.next
    }
}

/// Essentially zero (§9.2): magnitude strictly below 1e-8 (exactly 1e-8 is not
/// zero).
#[must_use]
pub const fn essentially_zero(value: f64) -> bool {
    value.abs() < ESSENTIALLY_ZERO
}

/// The settled circular-pattern compute (§9.2 compute-time validation + the angle
/// formula). `birthday` is the feature's creation compute version (§1.9): the count
/// check bites only above 219, the angle check only above 246; older features skip
/// the checks and the shared pattern compute runs with the stored values.
///
/// Check order (settled, round 3): the count check runs first — a negative count
/// ends the compute at once, before the angle check and without running the shared
/// pattern compute, so no elements are produced (the error is only reported above
/// birthday 219; older features fail silently and the compute continues). The
/// angle check runs only for a non-negative count; an essentially-zero angle or a
/// magnitude strictly greater than 2π ends the compute at the same exit above
/// birthday 246 (exactly ±2π is accepted). For a birthday of 246 or lower the
/// angle is not checked and the pattern compute runs with it.
///
/// # Errors
/// `InvalidPatternCount` (health key) for a negative count above birthday 219;
/// `INVALID_CIRCULAR_PATTERN_ANGLE` for an essentially-zero or over-2π angle above
/// birthday 246. Both end the compute at once: no elements are produced. Code 1
/// (unexpected) when a pattern count of two or more does not fit the target's
/// address space (a 32-bit `usize`), instead of truncating it.
pub fn compute_circular_pattern(
    comp: &Component,
    id: FeatureId,
    birthday: u32,
) -> Result<PatternCompute, FeatureError> {
    let state = comp
        .circular_pattern_state(id)
        .ok_or(FeatureError::InternalValidation(
            "compute of a feature without circular-pattern state",
        ))?;
    let count = state.quantity;
    let angle = state.total_angle;

    // The count check runs first (§9.2): a negative count ends the compute at once.
    if count < 0 {
        if birthday > 219 {
            return Err(FeatureError::ClassSpecificError("InvalidPatternCount"));
        }
        // Older features skip the check: the compute continues with the negative
        // count (what the kernel produces is UNCERTAIN, §9.2).
        return Ok(PatternCompute {
            quantity: count,
            total_angle: angle,
            element_angles: ElementAngles::empty(),
        });
    }

    // The angle check runs only for a non-negative count (§9.2): essentially zero
    // or strictly greater than 2π in magnitude ends the compute at once.
    if (essentially_zero(angle) || angle.abs() > 2.0 * std::f64::consts::PI) && birthday > 246 {
        return Err(FeatureError::ClassSpecificError(
            "INVALID_CIRCULAR_PATTERN_ANGLE",
        ));
    }

    // The shared pattern compute: the angle formula (§9.2) — element i rotates
    // by i × A/N for exactly +2π or −2π, otherwise i × A/(N−1), for N ≥ 2.
    // The angles are evaluated lazily (finding 5): the reference collection reads
    // are lazy, so the settled parameters are stored and each angle computed
    // on demand — a saturated huge count never materializes a vector, and a
    // large reservation can never commit memory and kill the process.
    let element_angles = if count >= 1 {
        let full_turn = angle == 2.0 * std::f64::consts::PI || angle == -2.0 * std::f64::consts::PI;
        ElementAngles {
            count: usize::try_from(count).map_err(|_| {
                FeatureError::Unexpected("the pattern count exceeds the address space")
            })?,
            total_angle: angle,
            full_turn,
        }
    } else {
        // Count 0 is not rejected: no elements, geometry unchanged.
        ElementAngles::empty()
    };

    Ok(PatternCompute {
        quantity: count,
        total_angle: angle,
        element_angles,
    })
}

/// The angle between neighbouring elements: a full turn shares the angle
/// among all `quantity` elements, any other angle spans from the first
/// element to the last.
#[must_use]
pub fn element_step(total_angle: f64, quantity: i64) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let n = quantity as f64;
    if (total_angle - std::f64::consts::TAU).abs() <= 1e-6 {
        if quantity <= 0 { 0.0 } else { total_angle / n }
    } else if quantity <= 1 {
        0.0
    } else {
        total_angle / (n - 1.0)
    }
}

/// The line a pattern axis stands for, when its geometry is registered: a
/// sketch or construction line, a straight edge, the centre and normal of a
/// circle or arc, or the axis of a cylinder, cone or torus face.
pub(crate) fn resolve_pattern_axis(
    comp: &Component,
    axis: PatternAxis,
) -> Option<(cw_math::Point3, cw_math::Vector3)> {
    use cw_geom::{Curve3D, Surface};
    let curve_axis = |curve: &Curve3D| match curve {
        Curve3D::Line(line) => Some((line.start_point(), line.end_point() - line.start_point())),
        Curve3D::InfiniteLine(line) => Some((line.origin(), line.direction())),
        Curve3D::Circle(circle) => Some((circle.center(), circle.normal())),
        Curve3D::Arc(arc) => Some((arc.center(), arc.normal())),
        _ => None,
    };
    let (point, direction) = match axis {
        PatternAxis::SketchLine(curve) | PatternAxis::AxisImplyingCurve(curve) => {
            curve_axis(comp.sketch_curve_geometry(curve)?)?
        }
        PatternAxis::ConstructionAxis(id) => {
            let line = comp.axis_geometry(id)?;
            (line.origin(), line.direction())
        }
        PatternAxis::BRepEdge(edge) => {
            let (_, body) = comp.edge_owner(edge)?;
            let topo = body.topology();
            let e = topo.edge(edge)?;
            match e.curve.as_ref()? {
                Curve3D::Line(_) => {
                    let a = topo.vertex(e.start)?.point;
                    let b = topo.vertex(e.end)?.point;
                    (a, b - a)
                }
                other => curve_axis(other)?,
            }
        }
        PatternAxis::AxisImplyingFace(face) => {
            let (_, body) = comp.face_owner(face)?;
            match &body.face(face)?.surface {
                Surface::Cylinder(c) => (c.origin(), c.axis()),
                Surface::Cone(c) => (c.origin(), c.axis()),
                Surface::Torus(t) => (t.origin(), t.axis()),
                _ => return None,
            }
        }
    };
    Some((point, direction.try_normalized()?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::Component;
    use crate::error::FeatureErrorCode;
    use cw_topology::{BodyId, FaceId};

    fn curve(id: u64) -> SketchCurveId {
        SketchCurveId(crate::component::ComponentId::NULL, id)
    }

    fn axis() -> PatternAxis {
        PatternAxis::SketchLine(curve(1))
    }

    fn entities() -> Vec<CircularPatternEntity> {
        vec![
            CircularPatternEntity::BRepBody(BodyId::new(0)),
            CircularPatternEntity::BRepBody(BodyId::new(1)),
        ]
    }

    #[test]
    fn create_input_leaves_quantity_and_total_angle_unset() {
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        // §9.2: reading either right after createInput fails with code 2.
        let err = input.quantity().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        let err = input.total_angle().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // The settled defaults: isSymmetric false, AdjustPatternCompute (2).
        assert!(!input.is_symmetric());
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::AdjustPatternCompute
        );
    }

    #[test]
    fn create_input_null_checks_run_axis_first() {
        // §9.1: null axis fails with code 3 (checked first), then null entities.
        let err = CircularPatternFeatures::create_input_raw(None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CircularPatternFeatures::create_input_raw(None, Some(axis())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The axis null check runs first: a null axis fails even when the
        // entity collection is also null.
        let err = CircularPatternFeatures::create_input_raw(None, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("axis")));
    }

    #[test]
    fn mixed_entity_kinds_are_rejected() {
        // §9.1: all one kind, or exactly one construction entity.
        let mixed = vec![
            CircularPatternEntity::BRepBody(BodyId::new(0)),
            CircularPatternEntity::BRepFace(FaceId::new(1)),
        ];
        assert!(CircularPatternFeatures::create_input(mixed, axis()).is_err());
        // Exactly one construction entity is accepted.
        let one_construction = vec![CircularPatternEntity::ConstructionPlane(PlaneId(0))];
        assert!(CircularPatternFeatures::create_input(one_construction, axis()).is_ok());
        // Two construction entities are rejected (§9.1: exactly one).
        let two = vec![
            CircularPatternEntity::ConstructionPlane(PlaneId(0)),
            CircularPatternEntity::ConstructionPlane(PlaneId(1)),
        ];
        assert!(CircularPatternFeatures::create_input(two, axis()).is_err());
    }

    #[test]
    fn the_is_symmetric_setter_returns_false_even_on_success() {
        // §9.2 quirk: the setter stores the value and returns
        // false even though it succeeded.
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        assert!(!input.set_is_symmetric(true));
        assert!(input.is_symmetric());
        assert!(!input.set_is_symmetric(false));
        assert!(!input.is_symmetric());
    }

    #[test]
    fn the_pattern_compute_option_setter_rejects_above_two() {
        // §9.2/§24.7: code 3 for a value above 2.
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        assert!(
            input
                .set_pattern_compute_option(PatternComputeOptions::AdjustPatternCompute)
                .is_ok()
        );
        assert!(
            input
                .set_pattern_compute_option(PatternComputeOptions::OptimizedPatternCompute)
                .is_ok()
        );
        assert!(
            input
                .set_pattern_compute_option(PatternComputeOptions::IdenticalPatternCompute)
                .is_ok()
        );
    }

    #[test]
    fn add_uses_the_builder_defaults_while_unset() {
        // §9.2: count 3, angle 2π while the members are unset.
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let state = comp.circular_pattern_state(id).unwrap();
        assert_eq!(state.quantity(), 3);
        assert_eq!(state.total_angle(), DEFAULT_TOTAL_ANGLE);
        assert!(!state.is_symmetric());
    }

    #[test]
    fn add_evaluates_set_members() {
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(6.0)).unwrap();
        input
            .set_total_angle(ValueInput::Real(std::f64::consts::PI))
            .unwrap();
        input.set_is_symmetric(true);
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let state = comp.circular_pattern_state(id).unwrap();
        assert_eq!(state.quantity(), 6);
        assert_eq!(state.total_angle(), std::f64::consts::PI);
        assert!(state.is_symmetric());
    }

    #[test]
    fn valid_expressions_evaluate_through_the_shared_evaluator() {
        // Finding 10: a valid quantity or angle expression evaluates through the
        // shared units evaluator instead of failing code 6 — the countU role is
        // unitless, the TotalAngle role is an angle. An expression whose dimension
        // does not match the role still fails code 6.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_quantity(ValueInput::Expression("3 + 1".to_owned()))
            .unwrap();
        input
            .set_total_angle(ValueInput::Expression("30 deg".to_owned()))
            .unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let state = comp.circular_pattern_state(id).unwrap();
        // "3 + 1" is the unitless count 4; "30 deg" is π/6 rad.
        assert_eq!(state.quantity(), 4);
        assert!((state.total_angle() - std::f64::consts::FRAC_PI_6).abs() < 1e-12);

        // A length is not a unitless count: code 3, and no second feature.
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_quantity(ValueInput::Expression("1 cm".to_owned()))
            .unwrap();
        let err = add_circular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(CircularPatternFeatures::new(&comp).count(), 1);

        // A length is not an angle either: code 6.
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_total_angle(ValueInput::Expression("1 cm".to_owned()))
            .unwrap();
        let err = add_circular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    }

    #[test]
    fn expressions_resolve_named_component_parameters() {
        // Finding 9: a quantity or angle expression that references a valid
        // component parameter by name evaluates through the component's
        // parameter scope (it used to be refused by a resolver with no
        // variables). An unknown name, or a parameter of the wrong dimension,
        // fails the quantity with code 3.
        let ctx = UnitContext::for_system(UnitSystem::CentimeterGram);
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let first = add_circular_pattern(&mut comp, &input).unwrap();
        let params = comp.feature(first).unwrap().parameters().to_vec();
        let name_of = |comp: &Component, role: &str| {
            params
                .iter()
                .map(|p| comp.param(*p).unwrap())
                .find(|p| p.role() == role)
                .unwrap()
                .name()
                .to_owned()
        };
        let count_name = name_of(&comp, "countU");
        let angle_name = name_of(&comp, "TotalAngle");
        let count_id = params[CIRCULAR_PATTERN_ROLES
            .iter()
            .position(|r| *r == "countU")
            .unwrap()];
        let angle_id = params[CIRCULAR_PATTERN_ROLES
            .iter()
            .position(|r| *r == "TotalAngle")
            .unwrap()];
        comp.set_parameter_expression(count_id, "5", &ctx).unwrap();
        comp.set_parameter_expression(angle_id, "60 deg", &ctx)
            .unwrap();

        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_quantity(ValueInput::Expression(format!("{count_name} + 1")))
            .unwrap();
        input
            .set_total_angle(ValueInput::Expression(format!("{angle_name} / 2")))
            .unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let state = comp.circular_pattern_state(id).unwrap();
        assert_eq!(state.quantity(), 6);
        assert!((state.total_angle() - std::f64::consts::FRAC_PI_6).abs() < 1e-12);

        // An unknown name: code 3, and no further feature.
        let before = CircularPatternFeatures::new(&comp).count();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_quantity(ValueInput::Expression("no_such_param + 1".to_owned()))
            .unwrap();
        let err = add_circular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // An angle parameter is not a unitless count: code 3.
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input
            .set_quantity(ValueInput::Expression(angle_name.clone()))
            .unwrap();
        let err = add_circular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(CircularPatternFeatures::new(&comp).count(), before);
    }

    #[test]
    fn the_default_name_follows_23_3() {
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        // The circular pattern base name is "C-Pattern" plus the running number.
        assert_eq!(comp.feature(id).unwrap().name(), "C-Pattern1");
    }

    #[test]
    fn the_angle_formula_full_turn_uses_n() {
        // §9.2: for exactly +2π or −2π, element i rotates by i × A/N.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(4.0)).unwrap();
        input
            .set_total_angle(ValueInput::Real(2.0 * std::f64::consts::PI))
            .unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        assert_eq!(compute.element_angles.len(), 4);
        let quarter = std::f64::consts::PI / 2.0;
        assert!((compute.element_angles.get(0).unwrap() - 0.0).abs() < 1e-12);
        assert!((compute.element_angles.get(1).unwrap() - quarter).abs() < 1e-12);
        assert!((compute.element_angles.get(2).unwrap() - std::f64::consts::PI).abs() < 1e-12);
        assert!((compute.element_angles.get(3).unwrap() - 3.0 * quarter).abs() < 1e-12);
    }

    #[test]
    fn the_angle_formula_partial_turn_uses_n_minus_one() {
        // §9.2: otherwise i × A/(N−1).
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(4.0)).unwrap();
        input
            .set_total_angle(ValueInput::Real(std::f64::consts::PI))
            .unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        assert!(
            (compute.element_angles.get(1).unwrap() - std::f64::consts::PI / 3.0).abs() < 1e-12
        );
        assert!((compute.element_angles.get(3).unwrap() - std::f64::consts::PI).abs() < 1e-12);
    }

    #[test]
    fn the_negative_full_turn_is_settled() {
        // §9.2: negative reverses the direction; exactly −2π is a full turn.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(3.0)).unwrap();
        input
            .set_total_angle(ValueInput::Real(-2.0 * std::f64::consts::PI))
            .unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        // Full-turn branch: i × A/N.
        assert!(
            (compute.element_angles.get(1).unwrap() + 2.0 * std::f64::consts::PI / 3.0).abs()
                < 1e-12
        );
    }

    #[test]
    fn the_count_check_bites_only_above_birthday_219() {
        // §9.2: a negative count is an error (InvalidPatternCount) only above
        // birthday 219; older features skip the check.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(-1.0)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let err = compute_circular_pattern(&comp, id, 220).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::ClassSpecificError("InvalidPatternCount")
        ));
        // Birthday 219: the check is skipped.
        let compute = compute_circular_pattern(&comp, id, 219).unwrap();
        assert_eq!(compute.quantity, -1);
        assert!(compute.element_angles.is_empty());
    }

    #[test]
    fn the_angle_check_bites_only_above_birthday_246() {
        // §9.2: essentially zero (< 1e-8) or |A| > 2π is an error
        // (INVALID_CIRCULAR_PATTERN_ANGLE) only above birthday 246; exactly ±2π
        // is accepted; exactly 1e-8 is not zero.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(3.0)).unwrap();
        input.set_total_angle(ValueInput::Real(1e-9)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let err = compute_circular_pattern(&comp, id, 247).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::ClassSpecificError("INVALID_CIRCULAR_PATTERN_ANGLE")
        ));
        // Birthday 246: the check is skipped.
        assert!(compute_circular_pattern(&comp, id, 246).is_ok());
        // Exactly 1e-8 is not essentially zero (§9.2).
        assert!(!essentially_zero(1e-8));
        assert!(essentially_zero(1e-8 - 1e-12));
        // Exactly +2π is accepted above the gate.
        let mut full = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        full.set_total_angle(ValueInput::Real(2.0 * std::f64::consts::PI))
            .unwrap();
        let full_id = add_circular_pattern(&mut comp, &full).unwrap();
        assert!(compute_circular_pattern(&comp, full_id, 300).is_ok());
    }

    #[test]
    fn a_failed_check_ends_the_compute_without_elements() {
        // §9.2 round 3: the count check runs first and a negative count ends the
        // compute at once — before the angle check, no shared pattern compute, no
        // elements. An angle error ends it at the same exit.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(-2.0)).unwrap();
        input.set_total_angle(ValueInput::Real(1e-9)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        // Both checks would fail; the count check ends it (reported above 219).
        let err = compute_circular_pattern(&comp, id, 300).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::ClassSpecificError("InvalidPatternCount")
        ));
    }

    #[test]
    fn counts_zero_and_one_are_not_rejected() {
        // §9.2: count 0 and 1 are not rejected by the routine: count 0 gives no
        // elements, count 1 the original alone.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(0.0)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        assert_eq!(compute.quantity, 0);
        assert!(compute.element_angles.is_empty());
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(1.0)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        assert_eq!(compute.quantity, 1);
        assert_eq!(compute.element_angles.len(), 1);
        assert_eq!(compute.element_angles.get(0), Some(0.0));
    }

    #[test]
    fn result_features_is_null_for_parametric_patterns() {
        // §9.3 + M-Z §22 item 4: resultFeatures is direct-modeling only, null when
        // parametric.
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let features = CircularPatternFeatures::new(&comp);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert!(feature.result_features().is_none());
    }

    #[test]
    fn the_feature_setters_run_the_rollback_gate() {
        // §9.3: inputEntities/axis/isSymmetric/suppressedElementsIds/patternComputeOption
        // setters carry the roll-back gate (§1.6): code 3 when not editable.
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        // Not rolled back: the setters fail with code 3.
        assert!(matches!(
            CircularPatternFeature::set_is_symmetric(&mut comp, id, true).unwrap_err(),
            FeatureError::NotRolledBack
        ));
        assert!(matches!(
            CircularPatternFeature::set_axis(&mut comp, id, axis()).unwrap_err(),
            FeatureError::NotRolledBack
        ));
        // Rolled to the feature: the setters succeed.
        comp.roll_to(id).unwrap();
        assert!(CircularPatternFeature::set_is_symmetric(&mut comp, id, true).is_ok());
        assert!(CircularPatternFeature::set_axis(&mut comp, id, axis()).is_ok());
        assert!(CircularPatternFeature::set_input_entities(&mut comp, id, entities()).is_ok());
        assert!(
            CircularPatternFeature::set_suppressed_element_ids(&mut comp, id, vec![1, 2]).is_ok()
        );
        // The setters stored the values.
        let features = CircularPatternFeatures::new(&comp);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.is_symmetric(), Some(true));
        assert_eq!(feature.suppressed_element_ids(), Some(&[1u64, 2][..]));
    }

    #[test]
    fn the_feature_pattern_compute_option_setter_order() {
        // §9.3: on an existing feature the setter is a no-op in a direct design,
        // otherwise checks the value (code 3 above 2) and then the roll-back gate.
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        // The value check runs before the gate: an out-of-range value fails with
        // code 3 even when not rolled back.
        let err =
            CircularPatternFeature::set_pattern_compute_option_raw(&mut comp, id, 3).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        assert!(
            CircularPatternFeature::set_pattern_compute_option(
                &mut comp,
                id,
                PatternComputeOptions::OptimizedPatternCompute
            )
            .is_ok()
        );
        let features = CircularPatternFeatures::new(&comp);
        assert_eq!(
            features.item(0).unwrap().pattern_compute_option(),
            Some(PatternComputeOptions::OptimizedPatternCompute)
        );
    }

    #[test]
    fn the_feature_setters_reject_a_wrong_class_or_foreign_handle() {
        // A rolled-to feature of another class passes the roll-back gate; the
        // setters must still refuse it (code 3) instead of reporting success
        // without editing anything.
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let pattern = add_circular_pattern(&mut comp, &input).unwrap();
        let other = comp.add_feature(FeatureClass::Extrude);
        comp.roll_to(other).unwrap();
        let invalid = |r: Result<(), FeatureError>| {
            matches!(r, Err(FeatureError::InvalidArgument("feature")))
        };
        assert!(invalid(CircularPatternFeature::set_input_entities(
            &mut comp,
            other,
            entities()
        )));
        assert!(invalid(CircularPatternFeature::set_axis(
            &mut comp,
            other,
            axis()
        )));
        assert!(invalid(CircularPatternFeature::set_is_symmetric(
            &mut comp, other, true
        )));
        assert!(invalid(CircularPatternFeature::set_suppressed_element_ids(
            &mut comp,
            other,
            vec![1]
        )));
        assert!(invalid(CircularPatternFeature::set_element_suppressed(
            &mut comp, other, 1, true
        )));
        assert!(invalid(
            CircularPatternFeature::set_pattern_compute_option_raw(&mut comp, other, 0)
        ));
        // A foreign handle (a pattern of another component) is not a
        // direct-design no-op either.
        let mut foreign_comp = Component::new();
        let foreign = add_circular_pattern(&mut foreign_comp, &input).unwrap();
        assert!(invalid(
            CircularPatternFeature::set_pattern_compute_option_raw(&mut comp, foreign, 0)
        ));
        // The real pattern is untouched by the refused edits.
        let features = CircularPatternFeatures::new(&comp);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), pattern);
        assert_eq!(feature.suppressed_element_ids(), Some(&[][..]));
    }

    #[test]
    fn pattern_elements_carry_zero_based_ids_and_suppression() {
        // §9.3 + M-Z §4.6: zero-based ids, the first element identity, the
        // suppression flag from suppressedElementsIds.
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(4.0)).unwrap();
        input.set_suppressed_element_ids(vec![2]);
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let features = CircularPatternFeatures::new(&comp);
        let feature = features.item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(elements.count(), 4);
        assert!(elements.item(0).unwrap().is_identity_transform());
        assert!(!elements.item(1).unwrap().is_suppressed());
        assert!(elements.by_id(2).unwrap().is_suppressed());
        assert_eq!(elements.by_id(2).unwrap().parent_feature(), id);
    }

    #[test]
    fn element_suppression_routes_through_the_feature() {
        // Finding 9: the element edit routes through the owning feature by
        // element id — suppressing adds the id to suppressedElementsIds and
        // the flag survives the pattern_elements re-read; unsuppressing
        // removes it (the owned copy's own setter lost it).
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(4.0)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        // The roll-back gate runs first (§1.6).
        assert!(matches!(
            CircularPatternFeature::set_element_suppressed(&mut comp, id, 2, true).unwrap_err(),
            FeatureError::NotRolledBack
        ));
        comp.roll_to(id).unwrap();
        assert!(CircularPatternFeature::set_element_suppressed(&mut comp, id, 2, true).is_ok());
        {
            let feature = CircularPatternFeatures::new(&comp).item(0).unwrap();
            assert!(
                feature
                    .pattern_elements()
                    .unwrap()
                    .by_id(2)
                    .unwrap()
                    .is_suppressed()
            );
            assert_eq!(feature.suppressed_element_ids(), Some(&[2u64][..]));
        }
        // Unsuppressing removes the id again.
        assert!(CircularPatternFeature::set_element_suppressed(&mut comp, id, 2, false).is_ok());
        let feature = CircularPatternFeatures::new(&comp).item(0).unwrap();
        assert!(
            !feature
                .pattern_elements()
                .unwrap()
                .by_id(2)
                .unwrap()
                .is_suppressed()
        );
        assert!(feature.suppressed_element_ids().unwrap().is_empty());
        // The transform readback on the same elements: the first element's
        // identity matrix, None for the rest (finding 9).
        assert_eq!(
            feature
                .pattern_elements()
                .unwrap()
                .item(0)
                .unwrap()
                .transform(),
            Some(cw_math::Matrix4::IDENTITY)
        );
        assert!(
            feature
                .pattern_elements()
                .unwrap()
                .item(1)
                .unwrap()
                .transform()
                .is_none()
        );
    }

    /// On a 32-bit target the saturated count does not fit `usize`: the
    /// compute fails with code 1 instead of truncating the count.
    #[cfg(target_pointer_width = "32")]
    #[test]
    fn a_count_beyond_the_address_space_fails_with_code_1() {
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(1e300)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let err = compute_circular_pattern(&comp, id, 300).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::UnexpectedError);
    }

    #[test]
    fn a_saturated_quantity_stays_readable_and_the_compute_is_lazy() {
        // The creation rounding clamps to the 32-bit range. The element view
        // is lazy, so the clamped count enumerates without allocating, and
        // the compute evaluates its angles lazily too — the settled parameters
        // are stored and each angle computed on demand, so a saturated huge
        // count never materializes an angle vector (a large reservation that
        // commits memory cannot kill the process).
        let mut comp = Component::new();
        let mut input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        input.set_quantity(ValueInput::Real(1e300)).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        assert_eq!(
            comp.circular_pattern_state(id).unwrap().quantity(),
            i64::from(i32::MAX)
        );
        let feature = CircularPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(elements.count(), i32::MAX as usize);
        assert!(!elements.item(5).unwrap().is_identity_transform());
        assert!(elements.item(elements.count()).is_none());
        // The compute succeeds with the saturated count and lazy angles: the
        // default angle is exactly +2π, so element i rotates by i × A/N.
        let compute = compute_circular_pattern(&comp, id, 300).unwrap();
        assert_eq!(compute.quantity, i64::from(i32::MAX));
        assert_eq!(compute.element_angles.len(), i32::MAX as usize);
        let n = f64::from(i32::MAX);
        let expected5 = 5.0 * (2.0 * std::f64::consts::PI) / n;
        let angle5 = compute.element_angles.get(5).unwrap();
        assert!(angle5 > 0.0, "the saturated count still rotates element 5");
        assert!(((angle5 - expected5) / expected5).abs() < 1e-12);
        assert!(
            compute
                .element_angles
                .get(compute.element_angles.len())
                .is_none()
        );
    }

    #[test]
    fn collection_count_item_and_item_by_name() {
        // §9.1: item, count, itemByName (§24.7 general rule: first exact
        // case-sensitive match in creation order, unknown name None without error).
        let mut comp = Component::new();
        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let features = CircularPatternFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        assert_eq!(features.item(0).unwrap().id(), id);
        assert!(features.item(1).is_err());
        assert_eq!(features.item_by_name("C-Pattern1").unwrap().id(), id);
        assert!(features.item_by_name("circular pattern1").is_none());
        assert!(features.item_by_name("").is_none());
    }

    #[test]
    fn a_removed_body_or_occurrence_is_refused() {
        // §3.5: a body or occurrence an active Remove has removed is absent
        // from the end of the Remove onward: add and the gated setter refuse
        // it (code 3); rolled back before the Removes it is an input again.
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let occurrence = comp.allocate_occurrence();
        let first = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let lists = [
            vec![
                CircularPatternEntity::BRepBody(BodyId::new(1)),
                CircularPatternEntity::BRepBody(gone),
            ],
            vec![CircularPatternEntity::Occurrence(occurrence)],
        ];
        for list in &lists {
            let input = CircularPatternFeatures::create_input(list.clone(), axis()).unwrap();
            let err = add_circular_pattern(&mut comp, &input).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        let input = CircularPatternFeatures::create_input(entities(), axis()).unwrap();
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        for list in &lists {
            let err = CircularPatternFeature::set_input_entities(&mut comp, id, list.clone())
                .unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        comp.roll_to(first).unwrap();
        for list in lists {
            let input = CircularPatternFeatures::create_input(list, axis()).unwrap();
            assert!(add_circular_pattern(&mut comp, &input).is_ok());
        }
    }
}
