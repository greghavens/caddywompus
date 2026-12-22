//! The rectangular pattern feature family (M-Z §4.5): the
//! `RectangularPatternFeatures` collection, the `RectangularPatternFeatureInput`
//! request builder and the `RectangularPatternFeature` readback surface,
//! modelled on the settled §4.5 ground truth.
//!
//! Settled facts modelled here:
//! - §4.1 input-entity rules (shared by all pattern and mirror features): the
//!   collection holds BRepFace, PartFeature (any Feature), BRepBody or
//!   Occurrence objects and every entry must be the same type; or
//!   ConstructionPoint, ConstructionAxis or ConstructionPlane may be used
//!   instead, but then the collection must hold **exactly one** entry. The
//!   same-kind validation runs in `createInput` (the §9.1 circular-pattern
//!   precedent) and in the `inputEntities` feature setter.
//! - §4.5 direction entities: a linear edge, a construction axis, a sketch
//!   line or an existing RectangularPatternFeature. When a pattern feature is
//!   used, **both** direction-entity getters return that same feature (the
//!   rule is modelled for direction one; the direction-two-only case is a
//!   capture item, `UNCERTAIN.md`). `distanceOne`/`distanceTwo` may be
//!   negative to reverse the direction along that axis. With
//!   `ExtentPatternDistanceType` the value is the span from the first to the
//!   last instance; with `SpacingPatternDistanceType` it is the gap between
//!   neighbouring instances.
//! - §4.5 direction vectors (`directionOne`, `directionTwo`: Vector3D
//!   read-only, the positive direction): the vectors resolve from the entities
//!   in world space — the default direction-two rule (round 3, the
//!   reference behaviour, priority order: adjacent planar faces perpendicular
//!   to direction one →
//!   cylinder/cone axes perpendicular to direction one → work planes
//!   perpendicular to direction one → the kernel perpendicular vector;
//!   zero-length result raises code 2; both entities parallel → direction two
//!   is replaced by the perpendicular vector of direction one; a sketch-line
//!   sign points away from the other entity) — geometry resolution is not
//!   modelled at this layer (the circular `PatternAxis` precedent). The state
//!   carries `Option<Vector3D>` slots the compute layer fills; the readbacks
//!   return null until resolved (capture item, `UNCERTAIN.md`).
//! - §4.5 `RectangularPatternFeatureInput` (the input constructor):
//!   `quantityTwo` and `distanceTwo` start **unset**, and their input getters
//!   return null **without raising an error** until `setDirectionTwo` or the
//!   setter is called. The `quantityTwo` setter rejects null with code 3.
//!   RESOLVED at API level (round 3, the request builder): `add` fails with **code 2** if
//!   `distanceOne` or `quantityOne` is unset. When `quantityTwo` was never
//!   set, the request receives a direction-two count of **3** (the helper's
//!   initial value), and when `distanceTwo` was never set it receives
//!   distance 0. With the extent distance type the per-instance spacing is
//!   `distance / (count - 1)`, with the spacing type it is the distance
//!   itself, and it is 0 whenever the count is below 2. With direction two
//!   unset the measured result is three coincident rows (§22.1).
//! - §4.5 `setDirectionTwo(directionTwoEntity or null, quantityTwo,
//!   distanceTwo)` defines all of direction two in one call and returns
//!   bool (the false path is unsettled — capture item, `UNCERTAIN.md`).
//! - §4.5 construction-geometry input (`ConstructionGeometryPatternType`, 4)
//!   with more than one input entity fails with code 3, and the pattern
//!   geometry is validated **first** (failure: code 3 with the validator's text —
//!   the text is a capture item, `UNCERTAIN.md`).
//! - §4.5 `isSymmetricInDirectionOne`/`isSymmetricInDirectionTwo`: bool RW,
//!   default **false** (the constructor clears both flags). **No value check.**
//! - §4.5 `patternDistanceType`: initialised to `ExtentPatternDistanceType`
//!   (0) when the input is created (constructor code); the setter
//!   accepts only 0 or 1 and fails with code 3 otherwise. `createInput`
//!   overrides it. (The enum is the shared `PatternDistanceType` introduced
//!   in path_pattern.rs.)
//! - §4.5 `patternComputeOption`: default **AdjustPatternCompute** (2 — the
//!   shared pattern-input constructor stores 2; this
//!   applies to Mirror, Path and Rectangular inputs). `targetBaseFeature`
//!   null.
//! - §4.5 `RectangularPatternFeature` (setters need rollTo): `inputEntities`,
//!   `directionOneEntity`, `directionTwoEntity`,
//!   `isSymmetricInDirectionOne`, `isSymmetricInDirectionTwo`,
//!   `patternDistanceType`, `suppressedElementsIds` and `patternComputeOption`
//!   are RW; `directionOne`/`directionTwo` are Vector3D read-only;
//!   `quantityOne`, `quantityTwo`, `distanceOne`, `distanceTwo` are
//!   ModelParameters, **null when non-parametric**; `patternElements` (§4.6),
//!   `resultFeatures` (**null when parametric** — the shared pattern implementation returns null
//!   for every parametric Mirror/Path/Rectangular pattern), `nativeObject`,
//!   `createForAssemblyContext` and `patternEntityType` follow.
//! - §4.6/§22.1 pattern elements: fresh rectangular patterns enumerate
//!   zero-based ids **along the first direction first**; quantity edits can
//!   change ids and break index/id equality (§22.1: nine coincident bodies
//!   for the unset-direction-two case — a 3 × 3 grid).
//! - §24.6 is silent on the rectangular-pattern roles. The shared pattern base
//!   data confirms `countU`; the rectangular-pattern data confirms `countV`; the two
//!   spacing parameters (§22.1 run 20261221T144608Z params d5/d6 = U spacing,
//!   V spacing) get the provisional roles `distanceU`/`distanceV` (capture
//!   item, `UNCERTAIN.md`). The model allocates `countU`, `countV`,
//!   `distanceU`, `distanceV` in that order (§22.1 d3–d6).
//! - §6.3 state pattern: the state readbacks return null for a direct feature;
//!   the role parameters are allocated on both design kinds (the shared add
//!   body allocates them), but the §4.5 ModelParameter readbacks settle null
//!   when non-parametric — the state-gated readbacks below model that.

use cw_topology::{BodyId, EdgeId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::{PatternComputeOptions, PatternEntityTypes};
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput, Vector3D};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::{ConstructionPointId, SketchCurveId};
use crate::parameter::ModelParameter;
use crate::path_pattern::PatternDistanceType;
use crate::pattern_elements::PatternElements;
use crate::sweep::ConstructionAxisId;

// ---------------------------------------------------------------------------
// Entities (§4.5 direction entities, §4.1 input entities)
// ---------------------------------------------------------------------------

/// One direction entity of a rectangular pattern (§4.5): a linear edge, a
/// construction axis, a sketch line, or an existing RectangularPatternFeature.
/// The model layer stores the entity; the direction vector resolves in world
/// space at request time (geometry resolution is not modelled at this layer —
/// the circular `PatternAxis` precedent).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RectangularDirectionEntity {
    /// A linear BRepEdge.
    BRepEdge(EdgeId),
    /// A ConstructionAxis.
    ConstructionAxis(ConstructionAxisId),
    /// A SketchLine.
    SketchLine(SketchCurveId),
    /// An existing RectangularPatternFeature.
    ExistingPattern(FeatureId),
}

impl RectangularDirectionEntity {
    /// The entity kind (§4.5): `"edge"`, `"construction-axis"`,
    /// `"sketch-line"` or `"pattern"`.
    #[must_use]
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::BRepEdge(_) => "edge",
            Self::ConstructionAxis(_) => "construction-axis",
            Self::SketchLine(_) => "sketch-line",
            Self::ExistingPattern(_) => "pattern",
        }
    }
}

/// One input entity of a rectangular pattern (§4.1/§4.5): all entities must be
/// one kind — BRepFace, Feature, BRepBody or Occurrence — mixed kinds are
/// rejected; or exactly one construction entity
/// (ConstructionPoint, ConstructionAxis or ConstructionPlane).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RectangularPatternEntity {
    /// A BRepFace.
    BRepFace(FaceId),
    /// A Feature (PartFeature — any feature).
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

impl RectangularPatternEntity {
    /// The kind discriminator the same-kind rule compares (§4.1): `"face"`,
    /// `"feature"`, `"body"`, `"occurrence"` or `"construction"` — a
    /// construction entity may not mix with any other kind, and at most one is
    /// accepted.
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

    /// The `patternEntityType` this entity reports (§4.5, §4.6).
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

/// The §4.1/§4.5 entity validation: the construction-geometry rule runs
/// **first** (§4.5: the pattern geometry validator runs before the request —
/// more than one entity under `ConstructionGeometryPatternType` fails with
/// code 3), then the same-kind rule (§4.1). An empty collection carries no
/// entity to pattern and is treated as a rejected argument (the settled ground
/// truth covers null only — capture item, `UNCERTAIN.md`).
fn validate_rectangular_entities(
    entities: &[RectangularPatternEntity],
) -> Result<(), FeatureError> {
    let Some(&first_entity) = entities.first() else {
        return Err(FeatureError::InvalidArgument(
            "the input entity collection is empty (§4.1)",
        ));
    };
    if first_entity.is_construction() && entities.len() > 1 {
        // §4.5: construction-geometry input with more than one entity fails.
        return Err(FeatureError::InvalidArgument(
            "construction-geometry input accepts at most one entity (§4.5)",
        ));
    }
    let first = first_entity.kind();
    if entities.iter().all(|e| e.kind() == first) {
        return Ok(());
    }
    Err(FeatureError::InvalidArgument(
        "the input entities must all be one kind (§4.1)",
    ))
}

// ---------------------------------------------------------------------------
// The request builder (§4.5)
// ---------------------------------------------------------------------------

/// The rectangular pattern request builder (§4.5): the input entities, the two
/// direction entities, the two quantities and the two distances, the distance
/// type, the two symmetry flags, the compute option and the target base
/// feature.
///
/// Defaults (§4.5, the input constructor): `quantityTwo`/`distanceTwo`
/// **unset** (their getters return null without an error until `setDirectionTwo`
/// or the setter is called), `isSymmetricInDirectionOne`/`isSymmetricInDirectionTwo`
/// false, `patternComputeOption` **AdjustPatternCompute** (2),
/// `patternDistanceType` **ExtentPatternDistanceType** (0, `createInput`
/// overrides it), `targetBaseFeature` null.
#[derive(Clone, Debug)]
pub struct RectangularPatternFeatureInput {
    /// `inputEntities` (§4.1/§4.5): all one kind, or exactly one construction
    /// entity.
    pub(crate) input_entities: Vec<RectangularPatternEntity>,
    /// `directionOneEntity` (§4.5): a linear edge, construction axis, sketch
    /// line or existing RectangularPatternFeature. Unset in the constructor.
    pub(crate) direction_one_entity: Option<RectangularDirectionEntity>,
    /// `directionTwoEntity` (§4.5): null selects the default second direction
    /// (90 degrees to direction one). Unset in the constructor.
    pub(crate) direction_two_entity: Option<RectangularDirectionEntity>,
    /// `quantityOne` (§4.5): the direction-one count, **including the seed**.
    /// Unset in the constructor; `add` fails with code 2 while it is unset.
    pub(crate) quantity_one: Option<ValueInput>,
    /// `quantityTwo` (§4.5): the direction-two count. Unset in the constructor;
    /// an unset member receives the helper's initial count 3 at `add`.
    pub(crate) quantity_two: Option<ValueInput>,
    /// `distanceOne` (§4.5): negative reverses direction. Unset in the
    /// constructor; `add` fails with code 2 while it is unset.
    pub(crate) distance_one: Option<ValueInput>,
    /// `distanceTwo` (§4.5): negative reverses direction. Unset in the
    /// constructor; an unset member receives distance 0 at `add`.
    pub(crate) distance_two: Option<ValueInput>,
    /// `patternDistanceType` (§4.5): initialised to `ExtentPatternDistanceType`
    /// when the input is created; `createInput` overrides it.
    pub(crate) pattern_distance_type: PatternDistanceType,
    /// `isSymmetricInDirectionOne` (§4.5): default false; no value check.
    pub(crate) is_symmetric_in_direction_one: bool,
    /// `isSymmetricInDirectionTwo` (§4.5): default false; no value check.
    pub(crate) is_symmetric_in_direction_two: bool,
    /// `patternComputeOption` (§4.5): default AdjustPatternCompute (2).
    pub(crate) pattern_compute_option: PatternComputeOptions,
    /// `targetBaseFeature` (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl Default for RectangularPatternFeatureInput {
    fn default() -> Self {
        Self {
            input_entities: Vec::new(),
            direction_one_entity: None,
            direction_two_entity: None,
            quantity_one: None,
            quantity_two: None,
            distance_one: None,
            distance_two: None,
            pattern_distance_type: PatternDistanceType::ExtentPatternDistanceType,
            is_symmetric_in_direction_one: false,
            is_symmetric_in_direction_two: false,
            pattern_compute_option: PatternComputeOptions::AdjustPatternCompute,
            target_base_feature: None,
        }
    }
}

impl RectangularPatternFeatureInput {
    /// A fresh request builder: every member unset or at its §4.5 default.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A fully-set input for test construction: two BRep faces, one linear-edge
    /// direction one, quantity one 3, distance one 2, extent distance type, and
    /// direction two set (count 2, distance 1). The direction vectors stay
    /// null (compute-layer resolution, §4.5).
    #[must_use]
    pub fn default_input() -> Self {
        let mut input = Self::new();
        input
            .set_input_entities(Some(vec![
                RectangularPatternEntity::BRepFace(FaceId::new(0)),
                RectangularPatternEntity::BRepFace(FaceId::new(1)),
            ]))
            .unwrap();
        input
            .set_direction_one_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))))
            .unwrap();
        input.set_quantity_one(ValueInput::Real(3.0));
        input.set_distance_one(ValueInput::Real(2.0));
        input.set_direction_two(None, ValueInput::Real(2.0), ValueInput::Real(1.0));
        input
    }

    /// `inputEntities` (get, §4.1/§4.5).
    #[must_use]
    pub fn input_entities(&self) -> &[RectangularPatternEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set, §4.1/§4.5): null fails with code 3, then the
    /// same-kind validation runs.
    pub fn set_input_entities(
        &mut self,
        entities: Option<Vec<RectangularPatternEntity>>,
    ) -> Result<(), FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        validate_rectangular_entities(&entities)?;
        self.input_entities = entities;
        Ok(())
    }

    /// `directionOneEntity` (get, §4.5): null while unset.
    #[must_use]
    pub const fn direction_one_entity(&self) -> Option<RectangularDirectionEntity> {
        self.direction_one_entity
    }

    /// `directionOneEntity` (set, §4.5): null fails with code 3.
    pub fn set_direction_one_entity(
        &mut self,
        entity: Option<RectangularDirectionEntity>,
    ) -> Result<(), FeatureError> {
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("directionOneEntity"));
        };
        self.direction_one_entity = Some(entity);
        Ok(())
    }

    /// `directionTwoEntity` (get, §4.5): null while unset (or after a null
    /// `setDirectionTwo` — the default second direction applies). When a
    /// pattern feature is used as direction one, both direction-entity getters
    /// return that same feature (§4.5).
    #[must_use]
    pub const fn direction_two_entity(&self) -> Option<RectangularDirectionEntity> {
        if let Some(RectangularDirectionEntity::ExistingPattern(id)) = self.direction_one_entity {
            return Some(RectangularDirectionEntity::ExistingPattern(id));
        }
        self.direction_two_entity
    }

    /// `directionTwoEntity` (set, §4.5): null resets direction two to the
    /// default second direction (§4.5).
    pub const fn set_direction_two_entity(&mut self, entity: Option<RectangularDirectionEntity>) {
        self.direction_two_entity = entity;
    }

    /// `directionOne` (get, §4.5): Vector3D read-only, the positive direction.
    /// The vector resolves from the direction entity in world space — geometry
    /// resolution is not modelled at this layer (the circular `PatternAxis`
    /// precedent), so the readback stays null (capture item, `UNCERTAIN.md`).
    #[must_use]
    pub const fn direction_one(&self) -> Option<Vector3D> {
        None
    }

    /// `directionTwo` (get, §4.5): Vector3D read-only, the positive direction.
    /// Resolution rules are not modelled at this layer (capture item,
    /// `UNCERTAIN.md`).
    #[must_use]
    pub const fn direction_two(&self) -> Option<Vector3D> {
        None
    }

    /// `quantityOne` (get, §4.5): null while unset.
    #[must_use]
    pub fn quantity_one(&self) -> Option<ValueInput> {
        self.quantity_one.clone()
    }

    /// `quantityOne` (set, §4.5).
    pub fn set_quantity_one(&mut self, quantity: ValueInput) {
        self.quantity_one = Some(quantity);
    }

    /// `quantityTwo` (get, §4.5): null while unset — no error (§4.5,
    /// the input constructor).
    #[must_use]
    pub fn quantity_two(&self) -> Option<ValueInput> {
        self.quantity_two.clone()
    }

    /// `quantityTwo` (set, §4.5): null fails with code 3.
    pub fn set_quantity_two(&mut self, quantity: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(quantity) = quantity else {
            return Err(FeatureError::NullArgument("quantityTwo"));
        };
        self.quantity_two = Some(quantity);
        Ok(())
    }

    /// `distanceOne` (get, §4.5): null while unset.
    #[must_use]
    pub fn distance_one(&self) -> Option<ValueInput> {
        self.distance_one.clone()
    }

    /// `distanceOne` (set, §4.5).
    pub fn set_distance_one(&mut self, distance: ValueInput) {
        self.distance_one = Some(distance);
    }

    /// `distanceTwo` (get, §4.5): null while unset — no error (§4.5).
    #[must_use]
    pub fn distance_two(&self) -> Option<ValueInput> {
        self.distance_two.clone()
    }

    /// `distanceTwo` (set, §4.5). (The null rejection §4.5 settles is
    /// `quantityTwo`-only; `distanceTwo` takes a value here.)
    pub fn set_distance_two(&mut self, distance: ValueInput) {
        self.distance_two = Some(distance);
    }

    /// `isSymmetricInDirectionOne` (get, §4.5): default false.
    #[must_use]
    pub const fn is_symmetric_in_direction_one(&self) -> bool {
        self.is_symmetric_in_direction_one
    }

    /// `isSymmetricInDirectionOne` (set, §4.5): no value check (§4.5).
    pub const fn set_is_symmetric_in_direction_one(&mut self, symmetric: bool) {
        self.is_symmetric_in_direction_one = symmetric;
    }

    /// `isSymmetricInDirectionTwo` (get, §4.5): default false.
    #[must_use]
    pub const fn is_symmetric_in_direction_two(&self) -> bool {
        self.is_symmetric_in_direction_two
    }

    /// `isSymmetricInDirectionTwo` (set, §4.5): no value check (§4.5).
    pub const fn set_is_symmetric_in_direction_two(&mut self, symmetric: bool) {
        self.is_symmetric_in_direction_two = symmetric;
    }

    /// `patternDistanceType` (get, §4.5).
    #[must_use]
    pub const fn pattern_distance_type(&self) -> PatternDistanceType {
        self.pattern_distance_type
    }

    /// `patternDistanceType` (set, §4.5): delegates to the raw setter, so the
    /// range check runs (only 0/1 exist).
    pub fn set_pattern_distance_type(
        &mut self,
        distance_type: PatternDistanceType,
    ) -> Result<(), FeatureError> {
        self.set_pattern_distance_type_raw(distance_type.api_value())
    }

    /// `patternDistanceType` (set, §4.5) from the raw API integer: only 0/1
    /// exist; anything else fails with code 3.
    pub fn set_pattern_distance_type_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !PatternDistanceType::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternDistanceType"));
        }
        self.pattern_distance_type = match value {
            0 => PatternDistanceType::ExtentPatternDistanceType,
            _ => PatternDistanceType::SpacingPatternDistanceType,
        };
        Ok(())
    }

    /// `patternComputeOption` (get, §4.5): default AdjustPatternCompute (2).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// `patternComputeOption` (set, §4.5): delegates to the raw setter, so the
    /// range check runs (values above 2 fail with code 3).
    pub fn set_pattern_compute_option(
        &mut self,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        self.set_pattern_compute_option_raw(option.api_value())
    }

    /// `patternComputeOption` (set, §4.5) from the raw API integer.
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

    /// `setDirectionTwo(directionTwoEntity or null, quantityTwo, distanceTwo)`
    /// (§4.5): defines all of direction two in one call. The bool return is
    /// unsettled — the model returns true; the false path is a capture item
    /// (`UNCERTAIN.md`).
    pub fn set_direction_two(
        &mut self,
        direction_two_entity: Option<RectangularDirectionEntity>,
        quantity_two: ValueInput,
        distance_two: ValueInput,
    ) -> bool {
        self.direction_two_entity = direction_two_entity;
        self.quantity_two = Some(quantity_two);
        self.distance_two = Some(distance_two);
        true
    }

    /// `targetBaseFeature` (get, §3 base-class member).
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
// Stored rectangular pattern state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric rectangular pattern feature (§4.5). Direct
/// features have no state (§6.3 state pattern): their state readbacks return
/// null.
#[derive(Clone, Debug)]
pub struct RectangularPatternState {
    input_entities: Vec<RectangularPatternEntity>,
    direction_one_entity: Option<RectangularDirectionEntity>,
    direction_two_entity: Option<RectangularDirectionEntity>,
    /// The settled direction-one count (the input value; the count includes the
    /// seed).
    quantity_one: i64,
    /// The settled direction-one distance (cm; a negative value reverses
    /// direction).
    distance_one: f64,
    /// The settled direction-two count: the helper's initial 3 when
    /// `quantityTwo` was never set (§4.5).
    quantity_two: i64,
    /// The settled direction-two distance: 0 when `distanceTwo` was never set
    /// (§4.5 — the three coincident rows of §22.1).
    distance_two: f64,
    pattern_distance_type: PatternDistanceType,
    is_symmetric_in_direction_one: bool,
    is_symmetric_in_direction_two: bool,
    pattern_compute_option: PatternComputeOptions,
    suppressed_element_ids: Vec<u64>,
    /// The `patternEntityType` the entities report (§4.5).
    pattern_entity_type: PatternEntityTypes,
    /// The direction vectors: `None` until the compute layer resolves them from
    /// the direction entities (§4.5; capture item, `UNCERTAIN.md`).
    direction_one_vector: Option<Vector3D>,
    direction_two_vector: Option<Vector3D>,
    /// The §24.6 role parameters (`countU`, `countV`, the provisional
    /// `distanceU`/`distanceV`), in allocation order.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl RectangularPatternState {
    /// The state from an input and the settled request values.
    pub(crate) fn new(
        input: &RectangularPatternFeatureInput,
        quantity_one: i64,
        distance_one: f64,
        quantity_two: i64,
        distance_two: f64,
    ) -> Self {
        let pattern_entity_type = input
            .input_entities
            .first()
            .map_or(PatternEntityTypes::FacesPatternType, |e| e.entity_type());
        Self {
            input_entities: input.input_entities.clone(),
            direction_one_entity: input.direction_one_entity,
            direction_two_entity: input.direction_two_entity,
            quantity_one,
            distance_one,
            quantity_two,
            distance_two,
            pattern_distance_type: input.pattern_distance_type,
            is_symmetric_in_direction_one: input.is_symmetric_in_direction_one,
            is_symmetric_in_direction_two: input.is_symmetric_in_direction_two,
            pattern_compute_option: input.pattern_compute_option,
            suppressed_element_ids: Vec::new(),
            pattern_entity_type,
            direction_one_vector: None,
            direction_two_vector: None,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The per-instance spacing (§4.5): with the extent distance type the value
    /// is `distance / (count - 1)`; with the spacing type it is the distance
    /// itself; it is 0 whenever the count is below 2.
    #[must_use]
    pub fn instance_spacing(distance: f64, count: i64, distance_type: PatternDistanceType) -> f64 {
        if count < 2 {
            0.0
        } else if matches!(
            distance_type,
            PatternDistanceType::ExtentPatternDistanceType
        ) {
            distance / ((count - 1) as f64)
        } else {
            distance
        }
    }

    /// The entities, all one kind or exactly one construction entity (§4.1).
    #[must_use]
    pub fn input_entities(&self) -> &[RectangularPatternEntity] {
        &self.input_entities
    }

    /// The direction-one entity (§4.5).
    #[must_use]
    pub const fn direction_one_entity(&self) -> Option<RectangularDirectionEntity> {
        self.direction_one_entity
    }

    /// The direction-two entity (§4.5): null selects the default second
    /// direction.
    #[must_use]
    pub const fn direction_two_entity(&self) -> Option<RectangularDirectionEntity> {
        self.direction_two_entity
    }

    /// The settled direction-one count (§4.5).
    #[must_use]
    pub const fn quantity_one(&self) -> i64 {
        self.quantity_one
    }

    /// The settled direction-one distance (cm; negative reverses, §4.5).
    #[must_use]
    pub const fn distance_one(&self) -> f64 {
        self.distance_one
    }

    /// The settled direction-two count: the helper's initial 3 when
    /// `quantityTwo` was never set (§4.5).
    #[must_use]
    pub const fn quantity_two(&self) -> i64 {
        self.quantity_two
    }

    /// The settled direction-two distance: 0 when `distanceTwo` was never set
    /// (§4.5 — the three coincident rows of §22.1).
    #[must_use]
    pub const fn distance_two(&self) -> f64 {
        self.distance_two
    }

    /// The distance type (§4.5).
    #[must_use]
    pub const fn pattern_distance_type(&self) -> PatternDistanceType {
        self.pattern_distance_type
    }

    /// Sets the distance type (§4.5, the feature setter path).
    pub fn set_pattern_distance_type(&mut self, distance_type: PatternDistanceType) {
        self.pattern_distance_type = distance_type;
    }

    /// The direction-one symmetry flag (§4.5): default false.
    #[must_use]
    pub const fn is_symmetric_in_direction_one(&self) -> bool {
        self.is_symmetric_in_direction_one
    }

    /// Sets the direction-one symmetry flag (§4.5).
    pub fn set_is_symmetric_in_direction_one(&mut self, symmetric: bool) {
        self.is_symmetric_in_direction_one = symmetric;
    }

    /// The direction-two symmetry flag (§4.5): default false.
    #[must_use]
    pub const fn is_symmetric_in_direction_two(&self) -> bool {
        self.is_symmetric_in_direction_two
    }

    /// Sets the direction-two symmetry flag (§4.5).
    pub fn set_is_symmetric_in_direction_two(&mut self, symmetric: bool) {
        self.is_symmetric_in_direction_two = symmetric;
    }

    /// The compute option (§4.5): default AdjustPatternCompute (2).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// Sets the compute option (§4.5).
    pub fn set_pattern_compute_option(&mut self, option: PatternComputeOptions) {
        self.pattern_compute_option = option;
    }

    /// The suppressed element ids (§4.5).
    #[must_use]
    pub fn suppressed_element_ids(&self) -> &[u64] {
        &self.suppressed_element_ids
    }

    /// Sets the suppressed element ids (§4.5).
    pub fn set_suppressed_element_ids(&mut self, ids: Vec<u64>) {
        self.suppressed_element_ids = ids;
    }

    /// The `patternEntityType` (§4.5).
    #[must_use]
    pub const fn pattern_entity_type(&self) -> PatternEntityTypes {
        self.pattern_entity_type
    }

    /// The direction-one vector (§4.5): null until the compute layer resolves
    /// it from the direction entity.
    #[must_use]
    pub const fn direction_one_vector(&self) -> Option<Vector3D> {
        self.direction_one_vector
    }

    /// The direction-two vector (§4.5): null until the compute layer resolves
    /// it (the default direction-two rule included).
    #[must_use]
    pub const fn direction_two_vector(&self) -> Option<Vector3D> {
        self.direction_two_vector
    }

    /// Stores the resolved direction vectors (the compute-layer path; §4.5
    /// geometry resolution is not modelled at this layer). The compute layer
    /// has not landed yet, so this hook is unused for now.
    #[allow(dead_code)]
    pub(crate) fn set_direction_vectors(&mut self, one: Option<Vector3D>, two: Option<Vector3D>) {
        self.direction_one_vector = one;
        self.direction_two_vector = two;
    }

    /// The role parameters, in allocation order.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }
}

// ---------------------------------------------------------------------------
// The §24.6 role parameters
// ---------------------------------------------------------------------------

/// The §24.6 rectangular-pattern role parameters: `countU` (confirmed by
/// the shared pattern-base data) and `countV` (confirmed by the
/// rectangular-pattern data), then the two spacing parameters
/// with the provisional roles `distanceU`/`distanceV` (§24.6 silent; §22.1 run
/// 20261221T144608Z params d5/d6 = U spacing, V spacing confirm the positions
/// but not the role names — capture item, `UNCERTAIN.md`). The order follows
/// §22.1 (d3–d6 = U count, V count, U spacing, V spacing).
const RECTANGULAR_PATTERN_ROLES: &[&str] = &["countU", "countV", "distanceU", "distanceV"];

// ---------------------------------------------------------------------------
// The creation routine (§4.5)
// ---------------------------------------------------------------------------

/// §4.5 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a same-kind or construction-geometry violation; code 2 while
/// `distanceOne` or `quantityOne` is unset (§4.5, the request builder);
/// code 6 for an expression member (not settled at this layer).
pub fn add_rectangular_pattern(
    comp: &mut Component,
    input: &RectangularPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_rectangular_pattern(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§4.5): the entities are
/// validated (the pattern geometry rule first), the four members resolve
/// (direction two defaults: count 3, distance 0), the feature is created with
/// the role parameters, and the state is stored on parametric designs only.
/// §3.5: a body or occurrence an active Remove has removed is absent in the
/// current timeline state, so it cannot be patterned (code 3).
fn check_removed_entities(
    comp: &Component,
    entities: &[RectangularPatternEntity],
) -> Result<(), FeatureError> {
    comp.check_body_inputs(entities.iter().filter_map(|entity| match entity {
        RectangularPatternEntity::BRepBody(body) => Some(body),
        _ => None,
    }))?;
    comp.check_occurrence_inputs(entities.iter().filter_map(|entity| match entity {
        RectangularPatternEntity::Occurrence(occurrence) => Some(occurrence),
        _ => None,
    }))
}

fn create_rectangular_pattern(
    comp: &mut Component,
    input: &RectangularPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The §4.1 same-kind rule and the §4.5 construction-geometry rule (the
    // pattern geometry validator runs first).
    validate_rectangular_entities(&input.input_entities)?;
    // §3.5: a removed body or occurrence is absent (code 3).
    check_removed_entities(comp, &input.input_entities)?;

    // The settled request values (§4.5, the request builder): `add`
    // fails with code 2 while `distanceOne` or `quantityOne` is unset. A set
    // value is evaluated as a real; an expression fails at this layer with code
    // 6 (the circular-pattern precedent).
    let quantity_one = match &input.quantity_one {
        // The conversion check (finding 5): an out-of-range real saturates (the
        // modelled integer-cast reading). The read side stays safe: the product
        // check clamps and the element view is lazy.
        Some(ValueInput::Real(v)) => *v as i64,
        Some(ValueInput::Expression(_)) => {
            return Err(FeatureError::Expression(
                "the rectangular-pattern quantityOne expression is not settled at this layer"
                    .to_owned(),
            ));
        }
        None => {
            return Err(FeatureError::InternalValidation(
                "quantityOne is unset: add fails with code 2 (§4.5 executeRequest)",
            ));
        }
    };
    let distance_one = match &input.distance_one {
        Some(ValueInput::Real(v)) => *v,
        Some(ValueInput::Expression(_)) => {
            return Err(FeatureError::Expression(
                "the rectangular-pattern distanceOne expression is not settled at this layer"
                    .to_owned(),
            ));
        }
        None => {
            return Err(FeatureError::InternalValidation(
                "distanceOne is unset: add fails with code 2 (§4.5 executeRequest)",
            ));
        }
    };
    // Direction two (§4.5): never set → the request receives the helper's
    // initial count 3 and distance 0 (the three coincident rows of §22.1).
    let quantity_two = match &input.quantity_two {
        // The conversion check (finding 5): an out-of-range real saturates (the
        // modelled integer-cast reading; see `quantityOne` above).
        Some(ValueInput::Real(v)) => *v as i64,
        Some(ValueInput::Expression(_)) => {
            return Err(FeatureError::Expression(
                "the rectangular-pattern quantityTwo expression is not settled at this layer"
                    .to_owned(),
            ));
        }
        None => 3,
    };
    let distance_two = match &input.distance_two {
        Some(ValueInput::Real(v)) => *v,
        Some(ValueInput::Expression(_)) => {
            return Err(FeatureError::Expression(
                "the rectangular-pattern distanceTwo expression is not settled at this layer"
                    .to_owned(),
            ));
        }
        None => 0.0,
    };

    // The request executes: the §24.6 role parameters are allocated in the
    // fixed source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::RectangularPattern, RECTANGULAR_PATTERN_ROLES)
    } else {
        comp.add_feature_without_timeline(
            FeatureClass::RectangularPattern,
            RECTANGULAR_PATTERN_ROLES,
        )
    };

    // The state is stored on parametric designs only (the §6.3 state pattern):
    // a direct feature has no timeline object, so its state readbacks return
    // null. The role parameters exist on both design kinds (the shared add body
    // allocates them), but §4.5 settles the ModelParameter readbacks as null
    // when non-parametric — the state-gated readbacks below model that.
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh rectangular pattern feature is not live",
                ));
            }
        };
        let mut state = RectangularPatternState::new(
            input,
            quantity_one,
            distance_one,
            quantity_two,
            distance_two,
        );
        state.set_param_ids(param_ids);
        comp.set_rectangular_pattern_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The collection (§4.5)
// ---------------------------------------------------------------------------

/// The `RectangularPatternFeatures` collection view (§4.5): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct RectangularPatternFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RectangularPatternFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The rectangular pattern features in creation order (§4.5).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::RectangularPattern)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§4.5): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<RectangularPatternFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(RectangularPatternFeature::new(self.comp, id))
    }

    /// `count` (§4.5): the live rectangular pattern features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§4.5): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RectangularPatternFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(RectangularPatternFeature::new(self.comp, id))
    }

    /// §4.5 `createInput(inputEntities, directionOneEntity, quantityOne,
    /// distanceOne, patternDistanceType)`: the members are stored through the
    /// input; the same-kind rule runs here (the §9.1 precedent).
    #[allow(clippy::too_many_arguments)]
    pub fn create_input(
        input_entities: Vec<RectangularPatternEntity>,
        direction_one_entity: RectangularDirectionEntity,
        quantity_one: ValueInput,
        distance_one: ValueInput,
        pattern_distance_type: PatternDistanceType,
    ) -> Result<RectangularPatternFeatureInput, FeatureError> {
        Self::create_input_raw(
            Some(input_entities),
            Some(direction_one_entity),
            Some(quantity_one),
            Some(distance_one),
            pattern_distance_type.api_value(),
        )
    }

    /// §4.5 `createInput` from the raw API: a null member fails with code 3 in
    /// argument order — `inputEntities`, `directionOneEntity`, `quantityOne`,
    /// `distanceOne` — then the `patternDistanceType` range check (only 0/1
    /// exist), then the same-kind validation. (The null order is not settled
    /// for this family — the §4.4 path-pattern order precedent; capture item,
    /// `UNCERTAIN.md`.)
    pub fn create_input_raw(
        input_entities: Option<Vec<RectangularPatternEntity>>,
        direction_one_entity: Option<RectangularDirectionEntity>,
        quantity_one: Option<ValueInput>,
        distance_one: Option<ValueInput>,
        pattern_distance_type: i32,
    ) -> Result<RectangularPatternFeatureInput, FeatureError> {
        // The null checks run in argument order.
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let Some(direction_one_entity) = direction_one_entity else {
            return Err(FeatureError::NullArgument("directionOneEntity"));
        };
        let Some(quantity_one) = quantity_one else {
            return Err(FeatureError::NullArgument("quantityOne"));
        };
        let Some(distance_one) = distance_one else {
            return Err(FeatureError::NullArgument("distanceOne"));
        };
        // The distance type only takes the two settled values.
        if !PatternDistanceType::in_range(pattern_distance_type) {
            return Err(FeatureError::EnumOutOfRange("patternDistanceType"));
        }
        // The same-kind rule (§4.1).
        validate_rectangular_entities(&input_entities)?;

        let mut input = RectangularPatternFeatureInput::new();
        input.input_entities = input_entities;
        input.direction_one_entity = Some(direction_one_entity);
        input.quantity_one = Some(quantity_one);
        input.distance_one = Some(distance_one);
        // `createInput` overrides the distance type (§4.5).
        input.pattern_distance_type = match pattern_distance_type {
            0 => PatternDistanceType::ExtentPatternDistanceType,
            _ => PatternDistanceType::SpacingPatternDistanceType,
        };
        Ok(input)
    }

    /// §4.5 `add(input)`: creates the rectangular pattern. See
    /// [`add_rectangular_pattern`].
    pub fn add(
        comp: &mut Component,
        input: &mut RectangularPatternFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_rectangular_pattern(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The feature view (§4.5)
// ---------------------------------------------------------------------------

/// The `RectangularPatternFeature` readback surface (§4.5).
#[derive(Clone, Copy, Debug)]
pub struct RectangularPatternFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> RectangularPatternFeature<'a> {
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

    fn state(&self) -> Option<&'a RectangularPatternState> {
        self.comp.rectangular_pattern_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// lookup is state-gated: §4.5 settles the ModelParameter readbacks as null
    /// when non-parametric.
    fn param_with_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        self.state().and_then(|s| {
            s.param_ids
                .iter()
                .find(|pid| self.comp.param(**pid).is_some_and(|p| p.role() == role))
                .and_then(|pid| self.comp.param(*pid))
        })
    }

    /// `inputEntities` (get, §4.1/§4.5): null for a direct feature (§6.3).
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [RectangularPatternEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `directionOneEntity` (get, §4.5): null for a direct feature (§6.3).
    #[must_use]
    pub fn direction_one_entity(&self) -> Option<RectangularDirectionEntity> {
        self.state().and_then(|s| s.direction_one_entity)
    }

    /// `directionTwoEntity` (get, §4.5): null for a direct feature (§6.3); a
    /// null entity selects the default second direction. When a pattern feature
    /// is used as direction one, both direction-entity getters return that same
    /// feature (§4.5).
    #[must_use]
    pub fn direction_two_entity(&self) -> Option<RectangularDirectionEntity> {
        let state = self.state()?;
        if let Some(RectangularDirectionEntity::ExistingPattern(id)) = state.direction_one_entity {
            return Some(RectangularDirectionEntity::ExistingPattern(id));
        }
        state.direction_two_entity
    }

    /// `directionOne` (get, §4.5): Vector3D read-only, the positive direction.
    /// Null until the compute layer resolves the vector from the direction
    /// entity (geometry resolution is not modelled at this layer — capture
    /// item, `UNCERTAIN.md`).
    #[must_use]
    pub fn direction_one(&self) -> Option<Vector3D> {
        self.state().and_then(|s| s.direction_one_vector)
    }

    /// `directionTwo` (get, §4.5): Vector3D read-only, the positive direction.
    /// Null until the compute layer resolves it (the default direction-two rule
    /// included — capture item, `UNCERTAIN.md`).
    #[must_use]
    pub fn direction_two(&self) -> Option<Vector3D> {
        self.state().and_then(|s| s.direction_two_vector)
    }

    /// `quantityOne -> ModelParameter` (§4.5): **null when non-parametric**.
    /// Role `countU` (confirmed by the shared pattern-base data).
    #[must_use]
    pub fn quantity_one_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("countU")
    }

    /// `quantityTwo -> ModelParameter` (§4.5): **null when non-parametric**.
    /// Role `countV` (confirmed by the rectangular-pattern data).
    #[must_use]
    pub fn quantity_two_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("countV")
    }

    /// `distanceOne -> ModelParameter` (§4.5): **null when non-parametric**. A
    /// negative value reverses direction. Role `distanceU` (provisional —
    /// capture item, `UNCERTAIN.md`).
    #[must_use]
    pub fn distance_one_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("distanceU")
    }

    /// `distanceTwo -> ModelParameter` (§4.5): **null when non-parametric**. A
    /// negative value reverses direction. Role `distanceV` (provisional —
    /// capture item, `UNCERTAIN.md`).
    #[must_use]
    pub fn distance_two_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("distanceV")
    }

    /// `isSymmetricInDirectionOne` (get, §4.5): null for a direct feature
    /// (§6.3); default false.
    #[must_use]
    pub fn is_symmetric_in_direction_one(&self) -> Option<bool> {
        self.state().map(|s| s.is_symmetric_in_direction_one)
    }

    /// `isSymmetricInDirectionTwo` (get, §4.5): null for a direct feature
    /// (§6.3); default false.
    #[must_use]
    pub fn is_symmetric_in_direction_two(&self) -> Option<bool> {
        self.state().map(|s| s.is_symmetric_in_direction_two)
    }

    /// `patternDistanceType` (get, §4.5): null for a direct feature (§6.3).
    #[must_use]
    pub fn pattern_distance_type(&self) -> Option<PatternDistanceType> {
        self.state().map(|s| s.pattern_distance_type)
    }

    /// `patternComputeOption` (get, §4.5): null for a direct feature (§6.3).
    #[must_use]
    pub fn pattern_compute_option(&self) -> Option<PatternComputeOptions> {
        self.state().map(|s| s.pattern_compute_option)
    }

    /// `suppressedElementsIds` (get [RB on set], §4.5): the ids of the
    /// suppressed pattern elements.
    #[must_use]
    pub fn suppressed_element_ids(&self) -> Option<&'a [u64]> {
        self.state().map(|s| s.suppressed_element_ids.as_slice())
    }

    /// `patternElements -> PatternElements` (§4.5, §4.6): the settled element
    /// list — zero-based ids along the first direction first (§22.1), the
    /// first element identity, the suppression flag from
    /// `suppressedElementsIds`. The count is the grid `quantityOne ×
    /// quantityTwo` (§22.1: nine coincident bodies for the unset-direction-two
    /// case — a 3 × 3 grid; the count rule is a capture item, `UNCERTAIN.md`).
    /// The product is checked (finding 5): an overflowing product clamps to the
    /// representable maximum, and the lazy span view allocates nothing per
    /// read, so a huge grid stays readable.
    #[must_use]
    pub fn pattern_elements(&self) -> Option<PatternElements> {
        let state = self.state()?;
        // The product check (finding 5): the count saturates — the lazy span
        // view allocates nothing per read, so the saturated count stays
        // readable.
        let count =
            (state.quantity_one.max(0) as u64).saturating_mul(state.quantity_two.max(0) as u64);
        Some(PatternElements::span(
            self.feature,
            count,
            state.suppressed_element_ids.clone(),
        ))
    }

    /// `resultFeatures -> ObjectCollection` (§4.5): **null when parametric** —
    /// the shared pattern implementation
    /// returns null for every parametric Mirror/Path/Rectangular pattern. A
    /// direct-modeling pattern returns a new collection of every sub-feature of
    /// that pattern; the sub-features are
    /// kernel output and are not modelled at this layer, so a direct design
    /// also reads `None` here (pin, `UNCERTAIN.md`).
    #[must_use]
    pub fn result_features(&self) -> Option<Vec<FeatureId>> {
        None
    }

    /// `patternEntityType -> PatternEntityTypes` (§4.5).
    #[must_use]
    pub fn pattern_entity_type(&self) -> Option<PatternEntityTypes> {
        self.state().map(|s| s.pattern_entity_type)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§4.5, all setters need rollTo): associated functions
    // over the component, the house pattern for feature-side setters (chamfer
    // §8.4 precedent).
    // -----------------------------------------------------------------------

    /// `inputEntities` (set [RB], §4.1/§4.5): the roll-back gate first (code 3
    /// when not editable), then the same validation as `createInput`.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<RectangularPatternEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        validate_rectangular_entities(&entities)?;
        check_removed_entities(comp, &entities)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.input_entities = entities;
        }
        Ok(())
    }

    /// `directionOneEntity` (set [RB], §4.5): the roll-back gate first.
    pub fn set_direction_one_entity(
        comp: &mut Component,
        feature: FeatureId,
        entity: RectangularDirectionEntity,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.direction_one_entity = Some(entity);
        }
        Ok(())
    }

    /// `directionTwoEntity` (set [RB], §4.5): the roll-back gate first; null
    /// resets direction two to the default second direction (§4.5).
    pub fn set_direction_two_entity(
        comp: &mut Component,
        feature: FeatureId,
        entity: Option<RectangularDirectionEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.direction_two_entity = entity;
        }
        Ok(())
    }

    /// `isSymmetricInDirectionOne` (set [RB], §4.5): no value check (§4.5); the
    /// roll-back gate first.
    pub fn set_is_symmetric_in_direction_one(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.set_is_symmetric_in_direction_one(symmetric);
        }
        Ok(())
    }

    /// `isSymmetricInDirectionTwo` (set [RB], §4.5): no value check (§4.5); the
    /// roll-back gate first.
    pub fn set_is_symmetric_in_direction_two(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.set_is_symmetric_in_direction_two(symmetric);
        }
        Ok(())
    }

    /// `patternDistanceType` (set [RB], §4.5): delegates to the raw setter, so
    /// the range check runs (values above 1 fail with code 3).
    pub fn set_pattern_distance_type(
        comp: &mut Component,
        feature: FeatureId,
        distance_type: PatternDistanceType,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_distance_type_raw(comp, feature, distance_type.api_value())
    }

    /// `patternDistanceType` (set [RB], §4.5) from the raw API integer: the
    /// value check runs first (only 0/1 exist), then the roll-back
    /// gate.
    pub fn set_pattern_distance_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !PatternDistanceType::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternDistanceType"));
        }
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        let distance_type = match value {
            0 => PatternDistanceType::ExtentPatternDistanceType,
            _ => PatternDistanceType::SpacingPatternDistanceType,
        };
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.set_pattern_distance_type(distance_type);
        }
        Ok(())
    }

    /// `suppressedElementsIds` (set [RB], §4.5): the roll-back gate first.
    pub fn set_suppressed_element_ids(
        comp: &mut Component,
        feature: FeatureId,
        ids: Vec<u64>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.set_suppressed_element_ids(ids);
        }
        Ok(())
    }

    /// `PatternElement.isSuppressed` (set, §4.6) routed through the owning
    /// feature by element id (finding 9): suppressing adds the id to
    /// `suppressedElementsIds`, unsuppressing removes it — the edit survives
    /// the next `pattern_elements` re-read (the element copy's own setter
    /// mutates the copy alone). The roll-back gate runs first.
    pub fn set_element_suppressed(
        comp: &mut Component,
        feature: FeatureId,
        element_id: u64,
        suppressed: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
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

    /// `patternComputeOption` (set [RB], §4.5): delegates to the raw setter, so
    /// the range check runs (values above 2 fail with code 3).
    pub fn set_pattern_compute_option(
        comp: &mut Component,
        feature: FeatureId,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_compute_option_raw(comp, feature, option.api_value())
    }

    /// `patternComputeOption` (set [RB], §4.5) from the raw API integer: the
    /// value check runs first (code 3 above 2, the circular-pattern precedent
    /// for the same enum), then the roll-back gate.
    pub fn set_pattern_compute_option_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !PatternComputeOptions::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternComputeOption"));
        }
        comp.rollback_state(feature).check()?;
        require_rectangular_pattern(comp, feature)?;
        let option = match value {
            0 => PatternComputeOptions::OptimizedPatternCompute,
            1 => PatternComputeOptions::IdenticalPatternCompute,
            _ => PatternComputeOptions::AdjustPatternCompute,
        };
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.set_pattern_compute_option(option);
        }
        Ok(())
    }
}

/// Ownership and class check shared by the gated setters: the handle must
/// name a live rectangular-pattern feature of this component. A wrong-class
/// handle that passes the roll-back gate fails with code 3 instead of
/// reporting success without editing anything (the typed API cannot hold
/// such a handle, so the edit has no target).
fn require_rectangular_pattern(comp: &Component, feature: FeatureId) -> Result<(), FeatureError> {
    match comp.feature(feature) {
        Some(f) if f.class() == FeatureClass::RectangularPattern => Ok(()),
        _ => Err(FeatureError::InvalidArgument("feature")),
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::parameter::role_units;
    use crate::{Component, add_rectangular_pattern};
    use cw_topology::EdgeId;

    fn entities() -> Vec<RectangularPatternEntity> {
        vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::BRepFace(FaceId::new(1)),
        ]
    }

    fn direction_one() -> RectangularDirectionEntity {
        RectangularDirectionEntity::BRepEdge(EdgeId::new(0))
    }

    fn full_input() -> RectangularPatternFeatureInput {
        let mut input = RectangularPatternFeatures::create_input(
            entities(),
            direction_one(),
            ValueInput::Real(3.0),
            ValueInput::Real(2.0),
            PatternDistanceType::ExtentPatternDistanceType,
        )
        .unwrap();
        input.set_direction_two(None, ValueInput::Real(2.0), ValueInput::Real(1.0));
        input
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §4.5 defaults (the input constructor): quantityTwo/distanceTwo
        // unset (their getters return null without an error), symmetry flags
        // false, patternComputeOption AdjustPatternCompute, distance type
        // Extent, no target base feature.
        let input = RectangularPatternFeatureInput::new();
        assert!(input.quantity_two().is_none());
        assert!(input.distance_two().is_none());
        assert!(!input.is_symmetric_in_direction_one());
        assert!(!input.is_symmetric_in_direction_two());
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::AdjustPatternCompute
        );
        assert_eq!(
            input.pattern_distance_type(),
            PatternDistanceType::ExtentPatternDistanceType
        );
        assert!(input.target_base_feature().is_none());
        assert!(input.input_entities().is_empty());
        assert!(input.direction_one_entity().is_none());
        assert!(input.quantity_one().is_none());
        assert!(input.distance_one().is_none());
        // The direction vectors resolve at the compute layer: null here.
        assert!(input.direction_one().is_none());
        assert!(input.direction_two().is_none());

        // §4.5 null order (argument order): entities, directionOneEntity,
        // quantityOne, distanceOne (code 3 each).
        let err =
            RectangularPatternFeatures::create_input_raw(None, None, None, None, 0).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err =
            RectangularPatternFeatures::create_input_raw(Some(entities()), None, None, None, 0)
                .unwrap_err();
        assert!(matches!(
            err,
            FeatureError::NullArgument("directionOneEntity")
        ));
        let err = RectangularPatternFeatures::create_input_raw(
            Some(entities()),
            Some(direction_one()),
            None,
            None,
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("quantityOne")));
        let err = RectangularPatternFeatures::create_input_raw(
            Some(entities()),
            Some(direction_one()),
            Some(ValueInput::Real(3.0)),
            None,
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distanceOne")));
    }

    #[test]
    fn create_input_stores_members_and_validates_kinds() {
        let input = RectangularPatternFeatures::create_input(
            entities(),
            direction_one(),
            ValueInput::Real(3.0),
            ValueInput::Real(2.0),
            PatternDistanceType::SpacingPatternDistanceType,
        )
        .unwrap();
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.direction_one_entity(), Some(direction_one()));
        assert_eq!(input.quantity_one(), Some(ValueInput::Real(3.0)));
        assert_eq!(input.distance_one(), Some(ValueInput::Real(2.0)));
        assert_eq!(
            input.pattern_distance_type(),
            PatternDistanceType::SpacingPatternDistanceType
        );
        // The distance type check: only 0/1 exist.
        let err = RectangularPatternFeatures::create_input_raw(
            Some(entities()),
            Some(direction_one()),
            Some(ValueInput::Real(3.0)),
            Some(ValueInput::Real(2.0)),
            2,
        )
        .unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternDistanceType")
        ));
        // Chaining the same-kind rule through create_input_raw: a mixed-kind
        // list fails (§4.1).
        let mixed = vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::BRepBody(BodyId::new(0)),
        ];
        let err = RectangularPatternFeatures::create_input_raw(
            Some(mixed),
            Some(direction_one()),
            Some(ValueInput::Real(3.0)),
            Some(ValueInput::Real(2.0)),
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // Two construction entities fail (§4.1: exactly one; §4.5: the
        // construction-geometry validator runs first).
        let two_construction = vec![
            RectangularPatternEntity::ConstructionPlane(PlaneId(0)),
            RectangularPatternEntity::ConstructionAxis(ConstructionAxisId(
                crate::component::ComponentId::NULL,
                0,
            )),
        ];
        let err = RectangularPatternFeatures::create_input_raw(
            Some(two_construction),
            Some(direction_one()),
            Some(ValueInput::Real(3.0)),
            Some(ValueInput::Real(2.0)),
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
    }

    #[test]
    fn input_setters_reject_null_and_out_of_range() {
        let mut input = RectangularPatternFeatureInput::new();
        // §24.7 general rule: null entities/directionOneEntity fail with code
        // 3; patternDistanceType above 1 and patternComputeOption above 2 fail
        // with code 3; quantityTwo rejects null with code 3 (§4.5).
        let err = input.set_input_entities(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = input.set_direction_one_entity(None).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::NullArgument("directionOneEntity")
        ));
        let err = input.set_quantity_two(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("quantityTwo")));
        let err = input.set_pattern_distance_type_raw(2).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternDistanceType")
        ));
        let err = input.set_pattern_compute_option_raw(3).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternComputeOption")
        ));
        // A non-null/in-range set stores.
        input.set_input_entities(Some(entities())).unwrap();
        input
            .set_direction_one_entity(Some(direction_one()))
            .unwrap();
        input.set_quantity_two(Some(ValueInput::Real(2.0))).unwrap();
        input.set_is_symmetric_in_direction_one(true);
        input.set_is_symmetric_in_direction_two(true);
        input
            .set_pattern_distance_type(PatternDistanceType::SpacingPatternDistanceType)
            .unwrap();
        input
            .set_pattern_compute_option(PatternComputeOptions::OptimizedPatternCompute)
            .unwrap();
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.quantity_two(), Some(ValueInput::Real(2.0)));
        assert!(input.is_symmetric_in_direction_one());
        assert!(input.is_symmetric_in_direction_two());
        assert_eq!(
            input.pattern_distance_type(),
            PatternDistanceType::SpacingPatternDistanceType
        );
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::OptimizedPatternCompute
        );
        // The role units: the counts are unitless, the distances cm (§24.6).
        assert_eq!(role_units("countU"), "");
        assert_eq!(role_units("countV"), "");
        assert_eq!(role_units("distanceU"), "cm");
        assert_eq!(role_units("distanceV"), "cm");
    }

    #[test]
    fn set_direction_two_defines_all_of_direction_two() {
        let mut input = RectangularPatternFeatureInput::new();
        // §4.5: setDirectionTwo defines all of direction two in one call and
        // returns bool (the false path unsettled — modelled true).
        assert!(input.set_direction_two(
            Some(direction_one()),
            ValueInput::Real(2.0),
            ValueInput::Real(1.0),
        ));
        assert_eq!(input.direction_two_entity(), Some(direction_one()));
        assert_eq!(input.quantity_two(), Some(ValueInput::Real(2.0)));
        assert_eq!(input.distance_two(), Some(ValueInput::Real(1.0)));
        // A null entity resets direction two to the default (§4.5).
        input.set_direction_two(None, ValueInput::Real(2.0), ValueInput::Real(1.0));
        assert!(input.direction_two_entity().is_none());
        // The standalone directionTwoEntity setter accepts null (reset).
        input.set_direction_two_entity(Some(direction_one()));
        assert_eq!(input.direction_two_entity(), Some(direction_one()));
        input.set_direction_two_entity(None);
        assert!(input.direction_two_entity().is_none());
    }

    #[test]
    fn direction_two_entity_pattern_feature_rule() {
        // §4.5: when a pattern feature is used as direction one, both
        // direction-entity getters return that same feature.
        let mut comp = Component::new();
        let seed = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        let mut input = full_input();
        input
            .set_direction_one_entity(Some(RectangularDirectionEntity::ExistingPattern(seed)))
            .unwrap();
        input.set_direction_two_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(9))));
        add_rectangular_pattern(&mut comp, &input).unwrap();
        let view = RectangularPatternFeatures::new(&comp);
        let feature = view.item(1).unwrap();
        // The input's getters: both report the pattern feature.
        assert_eq!(
            input.direction_one_entity(),
            Some(RectangularDirectionEntity::ExistingPattern(seed))
        );
        assert_eq!(
            input.direction_two_entity(),
            Some(RectangularDirectionEntity::ExistingPattern(seed))
        );
        // The feature's getters: same rule (state-gated).
        assert_eq!(
            feature.direction_one_entity(),
            Some(RectangularDirectionEntity::ExistingPattern(seed))
        );
        assert_eq!(
            feature.direction_two_entity(),
            Some(RectangularDirectionEntity::ExistingPattern(seed))
        );
    }

    #[test]
    fn add_creates_feature_with_role_params() {
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The role parameters are allocated in the fixed source order: the two
        // confirmed counts first, then the two provisional spacing roles.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 4);
        assert_eq!(f.class(), FeatureClass::RectangularPattern);
        let roles: Vec<&str> = f
            .parameters()
            .iter()
            .filter_map(|pid| comp.param(*pid))
            .map(|p| p.role())
            .collect();
        assert_eq!(roles, vec!["countU", "countV", "distanceU", "distanceV"]);
        // The state readbacks.
        assert_eq!(feature.input_entities().unwrap().len(), 2);
        assert_eq!(feature.direction_one_entity(), Some(direction_one()));
        assert_eq!(feature.direction_two_entity(), None);
        assert!(feature.direction_one().is_none());
        assert!(feature.direction_two().is_none());
        assert_eq!(
            feature.pattern_distance_type(),
            Some(PatternDistanceType::ExtentPatternDistanceType)
        );
        assert_eq!(feature.is_symmetric_in_direction_one(), Some(false));
        assert_eq!(feature.is_symmetric_in_direction_two(), Some(false));
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::AdjustPatternCompute)
        );
        assert_eq!(
            feature.pattern_entity_type(),
            Some(PatternEntityTypes::FacesPatternType)
        );
        // The ModelParameter readbacks (state-gated).
        assert!(
            feature
                .quantity_one_param()
                .is_some_and(|p| p.role() == "countU")
        );
        assert!(
            feature
                .quantity_two_param()
                .is_some_and(|p| p.role() == "countV")
        );
        assert!(
            feature
                .distance_one_param()
                .is_some_and(|p| p.role() == "distanceU")
        );
        assert!(
            feature
                .distance_two_param()
                .is_some_and(|p| p.role() == "distanceV")
        );
    }

    #[test]
    fn add_with_unset_quantity_one_or_distance_one_fails_code_2() {
        // §4.5 (the request builder): add fails with code 2 while
        // distanceOne or quantityOne is unset.
        let mut comp = Component::new();
        let mut input = full_input();
        input.quantity_one = None;
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
        let mut input = full_input();
        input.distance_one = None;
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_with_expression_fails_code_6() {
        // An expression member is not settled at this layer: code 6 (the
        // circular-pattern precedent).
        let mut comp = Component::new();
        let mut input = full_input();
        input.set_quantity_one(ValueInput::Expression("3 + 1".to_owned()));
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        let mut input = full_input();
        input.set_distance_one(ValueInput::Expression("2 cm".to_owned()));
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        let mut input = full_input();
        input
            .set_quantity_two(Some(ValueInput::Expression("2 + 1".to_owned())))
            .unwrap();
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        let mut input = full_input();
        input.set_distance_two(ValueInput::Expression("1 cm".to_owned()));
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_with_mixed_kinds_fails() {
        let mut comp = Component::new();
        // An input whose entity kinds were mixed after createInput fails at add.
        let mut input = full_input();
        input
            .input_entities
            .push(RectangularPatternEntity::BRepBody(BodyId::new(0)));
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
        // An empty collection fails (§4.1: no entity to pattern — capture
        // item, `UNCERTAIN.md`).
        let mut input = full_input();
        input.input_entities.clear();
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn direction_two_defaults_and_spacing_rule() {
        // §4.5: quantityTwo never set → the request receives count 3;
        // distanceTwo never set → distance 0 (the three coincident rows of
        // §22.1). The spacing rule: extent → distance/(count-1), spacing →
        // distance, 0 when count < 2.
        let mut comp = Component::new();
        let mut input = full_input();
        input.quantity_two = None;
        input.distance_two = None;
        add_rectangular_pattern(&mut comp, &input).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        let state = comp.rectangular_pattern_state(feature.id()).unwrap();
        assert_eq!(state.quantity_two(), 3);
        assert_eq!(state.distance_two(), 0.0);

        // The spacing rule itself.
        assert_eq!(
            RectangularPatternState::instance_spacing(
                2.0,
                3,
                PatternDistanceType::ExtentPatternDistanceType
            ),
            1.0
        );
        assert_eq!(
            RectangularPatternState::instance_spacing(
                2.0,
                3,
                PatternDistanceType::SpacingPatternDistanceType
            ),
            2.0
        );
        // Count below 2 → 0.
        assert_eq!(
            RectangularPatternState::instance_spacing(
                2.0,
                1,
                PatternDistanceType::ExtentPatternDistanceType
            ),
            0.0
        );
        assert_eq!(
            RectangularPatternState::instance_spacing(
                2.0,
                0,
                PatternDistanceType::SpacingPatternDistanceType
            ),
            0.0
        );
    }

    #[test]
    fn pattern_elements_are_a_quantity_grid() {
        // §4.6/§22.1: fresh rectangular patterns enumerate zero-based ids along
        // the first direction first; nine coincident bodies for the
        // unset-direction-two case is a 3 × 3 grid. The count rule is a capture
        // item (`UNCERTAIN.md`).
        let mut comp = Component::new();
        let mut input = full_input();
        input.quantity_two = None; // → 3
        input.distance_two = None; // → 0
        add_rectangular_pattern(&mut comp, &input).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        // quantityOne 3 × quantityTwo 3 = 9 elements, ids 0..8.
        assert_eq!(elements.count(), 9);
        for id in 0..9 {
            assert_eq!(elements.item(id).unwrap().id(), id as u64);
            assert!(!elements.item(id).unwrap().is_suppressed());
        }
        // The suppression flag reaches the element list (the gated setter
        // needs the marker rolled to the feature first, §1.6).
        let fid = feature.id();
        comp.roll_to(fid).unwrap();
        RectangularPatternFeature::set_suppressed_element_ids(&mut comp, fid, vec![1, 4]).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        assert!(elements.item(1).unwrap().is_suppressed());
        assert!(elements.item(4).unwrap().is_suppressed());
        assert!(!elements.item(0).unwrap().is_suppressed());
    }

    #[test]
    fn the_feature_setters_reject_a_wrong_class_handle() {
        // A rolled-to feature of another class passes the roll-back gate; the
        // setters must still refuse it (code 3) instead of reporting success
        // without editing anything.
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        let other = comp.add_feature(FeatureClass::Extrude);
        comp.roll_to(other).unwrap();
        let invalid = |r: Result<(), FeatureError>| {
            matches!(r, Err(FeatureError::InvalidArgument("feature")))
        };
        type F = RectangularPatternFeature<'static>;
        assert!(invalid(F::set_input_entities(&mut comp, other, entities())));
        assert!(invalid(F::set_direction_one_entity(
            &mut comp,
            other,
            direction_one()
        )));
        assert!(invalid(F::set_direction_two_entity(&mut comp, other, None)));
        assert!(invalid(F::set_is_symmetric_in_direction_one(
            &mut comp, other, true
        )));
        assert!(invalid(F::set_is_symmetric_in_direction_two(
            &mut comp, other, true
        )));
        assert!(invalid(F::set_pattern_distance_type_raw(
            &mut comp, other, 1
        )));
        assert!(invalid(F::set_suppressed_element_ids(
            &mut comp,
            other,
            vec![1]
        )));
        assert!(invalid(F::set_element_suppressed(
            &mut comp, other, 1, true
        )));
        assert!(invalid(F::set_pattern_compute_option_raw(
            &mut comp, other, 0
        )));
        // The real pattern is untouched by the refused edits.
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.suppressed_element_ids(), Some(&[][..]));
    }

    #[test]
    fn element_suppression_routes_through_the_feature() {
        // Finding 9: the routed element edit survives the pattern_elements
        // re-read (the owned copy's own setter lost it).
        let mut comp = Component::new();
        let mut input = full_input();
        input.quantity_two = None; // → 3
        input.distance_two = None; // → 0
        let id = add_rectangular_pattern(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        RectangularPatternFeature::set_element_suppressed(&mut comp, id, 4, true).unwrap();
        {
            let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
            assert!(
                feature
                    .pattern_elements()
                    .unwrap()
                    .by_id(4)
                    .unwrap()
                    .is_suppressed()
            );
            assert_eq!(feature.suppressed_element_ids(), Some(&[4u64][..]));
        }
        RectangularPatternFeature::set_element_suppressed(&mut comp, id, 4, false).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert!(
            !feature
                .pattern_elements()
                .unwrap()
                .by_id(4)
                .unwrap()
                .is_suppressed()
        );
        assert!(feature.suppressed_element_ids().unwrap().is_empty());
    }

    #[test]
    fn a_huge_grid_stays_readable() {
        // Finding 5: the quantity product is checked — an overflowing product
        // clamps to the representable maximum, and the lazy span view allocates
        // nothing per read, so the saturated count stays readable.
        let mut comp = Component::new();
        let mut input = full_input();
        input.set_quantity_one(ValueInput::Real(1e18));
        input.set_direction_two(None, ValueInput::Real(1e18), ValueInput::Real(1.0));
        add_rectangular_pattern(&mut comp, &input).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        // 1e18 × 1e18 overflows u64: the count clamps to the maximum.
        assert_eq!(elements.count(), usize::MAX);
        assert_eq!(elements.item(7).unwrap().id(), 7);
        assert!(elements.item(usize::MAX).is_none());
    }

    #[test]
    fn direct_design_has_no_state_but_keeps_the_role_params() {
        let mut comp = Component::new_direct();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // §6.3: a direct feature has no state, so its state readbacks are null.
        assert!(feature.input_entities().is_none());
        assert!(feature.direction_one_entity().is_none());
        assert!(feature.direction_two_entity().is_none());
        assert!(feature.direction_one().is_none());
        assert!(feature.direction_two().is_none());
        assert!(feature.pattern_distance_type().is_none());
        assert!(feature.pattern_compute_option().is_none());
        assert!(feature.pattern_entity_type().is_none());
        assert!(feature.pattern_elements().is_none());
        // §4.5: the ModelParameter readbacks are null when non-parametric.
        assert!(feature.quantity_one_param().is_none());
        assert!(feature.quantity_two_param().is_none());
        assert!(feature.distance_one_param().is_none());
        assert!(feature.distance_two_param().is_none());
        // The role parameters still exist on the feature (the shared add body
        // allocates them).
        assert_eq!(feature.feature().unwrap().parameters().len(), 4);
    }

    #[test]
    fn gated_setters_need_rollback() {
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        // The marker is at the end: the feature is not rolled back, so the gated
        // setters fail with code 3 (§1.6).
        let err = RectangularPatternFeature::set_is_symmetric_in_direction_one(&mut comp, id, true)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            RectangularPatternFeature::set_direction_one_entity(&mut comp, id, direction_one())
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        RectangularPatternFeature::set_is_symmetric_in_direction_one(&mut comp, id, true).unwrap();
        RectangularPatternFeature::set_is_symmetric_in_direction_two(&mut comp, id, true).unwrap();
        RectangularPatternFeature::set_direction_one_entity(
            &mut comp,
            id,
            RectangularDirectionEntity::SketchLine(SketchCurveId(
                crate::component::ComponentId::NULL,
                7,
            )),
        )
        .unwrap();
        RectangularPatternFeature::set_direction_two_entity(&mut comp, id, None).unwrap();
        RectangularPatternFeature::set_suppressed_element_ids(&mut comp, id, vec![2]).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.is_symmetric_in_direction_one(), Some(true));
        assert_eq!(feature.is_symmetric_in_direction_two(), Some(true));
        assert!(matches!(
            feature.direction_one_entity(),
            Some(RectangularDirectionEntity::SketchLine(_))
        ));
        assert_eq!(feature.direction_two_entity(), None);
        assert_eq!(feature.suppressed_element_ids(), Some(&[2u64][..]));
    }

    #[test]
    fn pattern_distance_type_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        // The value check runs before the gate.
        let err =
            RectangularPatternFeature::set_pattern_distance_type_raw(&mut comp, id, 2).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternDistanceType")
        ));
        // An in-range value with the marker at the end fails the gate.
        let err =
            RectangularPatternFeature::set_pattern_distance_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        RectangularPatternFeature::set_pattern_distance_type(
            &mut comp,
            id,
            PatternDistanceType::SpacingPatternDistanceType,
        )
        .unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.pattern_distance_type(),
            Some(PatternDistanceType::SpacingPatternDistanceType)
        );
    }

    #[test]
    fn pattern_compute_option_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        // The value check runs before the gate.
        let err = RectangularPatternFeature::set_pattern_compute_option_raw(&mut comp, id, 3)
            .unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternComputeOption")
        ));
        // An in-range value with the marker at the end fails the gate.
        let err = RectangularPatternFeature::set_pattern_compute_option_raw(&mut comp, id, 1)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        RectangularPatternFeature::set_pattern_compute_option(
            &mut comp,
            id,
            PatternComputeOptions::IdenticalPatternCompute,
        )
        .unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::IdenticalPatternCompute)
        );
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        let view = RectangularPatternFeatures::new(&comp);
        assert_eq!(view.count(), 1);
        // The default name is the class name plus the running number.
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(view.item_by_name(&name).is_some());
        assert!(view.item_by_name("Rectangular Pattern9999").is_none());
        assert_eq!(view.item(0).unwrap().id(), id);
        // Index out of range fails with code 3 (§1.2).
        let err = view.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn result_features_is_null() {
        let mut comp = Component::new();
        add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        // §4.5: resultFeatures is null when parametric (the shared
        // implementation returns null for every parametric pattern).
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert!(feature.result_features().is_none());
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
                RectangularPatternEntity::BRepBody(BodyId::new(1)),
                RectangularPatternEntity::BRepBody(gone),
            ],
            vec![RectangularPatternEntity::Occurrence(occurrence)],
        ];
        let with = |list: &Vec<RectangularPatternEntity>| {
            let mut input = full_input();
            input.input_entities = list.clone();
            input
        };
        for list in &lists {
            let err = add_rectangular_pattern(&mut comp, &with(list)).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        let id = add_rectangular_pattern(&mut comp, &full_input()).unwrap();
        comp.roll_to(id).unwrap();
        for list in &lists {
            let err = RectangularPatternFeature::set_input_entities(&mut comp, id, list.clone())
                .unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        comp.roll_to(first).unwrap();
        for list in &lists {
            assert!(add_rectangular_pattern(&mut comp, &with(list)).is_ok());
        }
    }
}
