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
//! - §4.5 direction entities: a linear edge (read as a line in the sense of
//!   its first co-edge), a construction axis (its infinite line), a sketch line
//!   (start to end, in world space) or an existing RectangularPatternFeature,
//!   which is only ever direction one. Setting a pattern feature as either
//!   direction moves it into the direction-one slot and clears direction two;
//!   while direction one is a pattern feature, both direction-entity getters
//!   return it. `distanceOne`/`distanceTwo` may be negative to reverse the
//!   direction along that axis. With `ExtentPatternDistanceType` the value is
//!   the span from the first to the last instance; with
//!   `SpacingPatternDistanceType` it is the gap between neighbouring instances.
//! - §4.5 direction vectors (`directionOne`, `directionTwo`: world-space unit
//!   vectors): the input getters resolve them from the direction entities and
//!   the registered geometry; `add` stores them and the feature getters return
//!   the stored vectors. With only direction one set, direction two follows the
//!   default rule: an adjacent planar face whose normal is perpendicular to
//!   direction one, then an adjacent cylinder or cone whose axis is, then a
//!   registered work plane whose normal is (each giving direction one × that
//!   vector), then the fallback perpendicular. A pattern feature as direction
//!   one lends its own two directions. With both set, a sketch line points away
//!   from the other entity's line, and parallel directions replace direction
//!   two by the fallback perpendicular of direction one. A zero-length
//!   direction, or an unset direction one, reads as code 2. Entities without
//!   registered geometry resolve to no vector.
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
//!   distanceTwo)` defines all of direction two in one call and always returns
//!   true: the two values may be null and are stored as null, a null entity
//!   clears direction two, and a pattern entity follows the slot rule above.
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
//! - The role parameters, in allocation order: `countU`, `CountV` (both
//!   unitless), `uSpaceDistance` and `vSpaceDistance` (both lengths).
//! - §6.3 state pattern: the state readbacks return null for a direct feature;
//!   the role parameters are allocated on both design kinds (the shared add
//!   body allocates them), but the §4.5 ModelParameter readbacks settle null
//!   when non-parametric — the state-gated readbacks below model that.

use cw_geom::{Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Tolerance, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::{PatternComputeOptions, PatternEntityTypes};
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput, Vector3D};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::{ConstructionPointId, PathEntity, SketchCurveId};
use crate::parameter::ModelParameter;
use crate::path_pattern::{PatternDistanceType, evaluate_distance, evaluate_quantity};
use crate::pattern_elements::{GridElements, PatternElements};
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

/// A grid count: negative counts hold no cells.
fn grid_count(quantity: i64) -> u64 {
    u64::try_from(quantity).unwrap_or(0)
}

/// Re-reads a rectangular pattern's counts from its `countU` and `CountV`
/// parameters after a parameter edit. A changed grid is appended to the
/// history, which keeps the element list in its edit order.
pub(crate) fn refresh_rectangular_quantities(comp: &mut Component, feature: FeatureId) {
    let Some(state) = comp.rectangular_pattern_state(feature) else {
        return;
    };
    let read = |index: usize| {
        state
            .param_ids
            .get(index)
            .and_then(|id| comp.params().value(*id, comp.document_units()).ok())
            .map(|v| v.round() as i64)
    };
    let (Some(q1), Some(q2)) = (read(0), read(1)) else {
        return;
    };
    let Some(state) = comp.rectangular_pattern_state_mut(feature) else {
        return;
    };
    state.quantity_one = q1;
    state.quantity_two = q2;
    let grid = (grid_count(q1), grid_count(q2));
    if state.grid_history.last() != Some(&grid) {
        state.grid_history.push(grid);
    }
    recompute_rectangular(comp, feature);
}

/// The message of a construction-geometry pattern given more than one entity.
const CONSTRUCTION_SINGLE: &str = "a construction-geometry pattern takes a single input entity";

/// The `inputEntities` setter rule (code 3): with more than one entity, no
/// entry at any position may be construction geometry.
fn check_construction_count(entities: &[RectangularPatternEntity]) -> Result<(), FeatureError> {
    if entities.len() > 1
        && entities
            .iter()
            .any(RectangularPatternEntity::is_construction)
    {
        return Err(FeatureError::InvalidArgument(CONSTRUCTION_SINGLE));
    }
    Ok(())
}

/// The entity step of `add`: an empty collection is an internal failure
/// (code 2); construction geometry must stand alone, and every other entity
/// must be the same type as the first (code 3 each).
fn check_add_entities(entities: &[RectangularPatternEntity]) -> Result<(), FeatureError> {
    let Some(&first) = entities.first() else {
        return Err(FeatureError::InternalValidation(
            "the input entity collection must hold at least one object",
        ));
    };
    if first.is_construction() && entities.len() != 1 {
        return Err(FeatureError::InvalidArgument(CONSTRUCTION_SINGLE));
    }
    if entities.iter().all(|e| e.kind() == first.kind()) {
        return Ok(());
    }
    Err(FeatureError::InvalidArgument(
        "the input entities must be of a single type",
    ))
}

/// The geometry check of a construction-geometry pattern (code 3): every
/// direction whose count is at least 2, whose spacing is nonzero and whose
/// vector is nonzero must move the copies off the entity. A plane fails for a
/// direction in the plane (the copies would be coplanar), an axis for a
/// direction along it (collinear); a point never fails.
fn check_construction_geometry(
    comp: &Component,
    entity: RectangularPatternEntity,
    directions: [(i64, f64, Option<Vector3D>); 2],
    distance_type: PatternDistanceType,
) -> Result<(), FeatureError> {
    let tol = Tolerance::GLOBAL;
    for (count, distance, vector) in directions {
        let spacing = RectangularPatternState::instance_spacing(distance, count, distance_type);
        let Some(v) = vector else {
            continue;
        };
        let d = Vector3::new(v.x, v.y, v.z);
        if count < 2 || spacing == 0.0 || d.is_zero_length() {
            continue;
        }
        match entity {
            RectangularPatternEntity::ConstructionPlane(plane) => {
                if let Some(p) = comp.plane_geometry(plane)
                    && d.is_perpendicular_to_with(p.normal(), tol)
                {
                    return Err(FeatureError::InvalidArgument(
                        "the pattern directions lie in the plane, so the copies would be coplanar: choose directions that leave the plane",
                    ));
                }
            }
            RectangularPatternEntity::ConstructionAxis(axis) => {
                if let Some(line) = comp.axis_geometry(axis)
                    && d.is_parallel_to_with(line.direction(), tol)
                {
                    return Err(FeatureError::InvalidArgument(
                        "the pattern directions run along the axis, so the copies would be collinear: choose other directions",
                    ));
                }
            }
            _ => {}
        }
    }
    Ok(())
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
    /// direction two set (count 2, distance 1).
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
        input.set_direction_two(
            None,
            Some(ValueInput::Real(2.0)),
            Some(ValueInput::Real(1.0)),
        );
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
        // The collection is stored before it is checked: a rejected list stays.
        let checked = check_construction_count(&entities);
        self.input_entities = entities;
        checked
    }

    /// `directionOneEntity` (get, §4.5): null while unset.
    #[must_use]
    pub const fn direction_one_entity(&self) -> Option<RectangularDirectionEntity> {
        self.direction_one_entity
    }

    /// `directionOneEntity` (set, §4.5): null fails with code 3. A pattern
    /// feature clears direction two.
    pub fn set_direction_one_entity(
        &mut self,
        entity: Option<RectangularDirectionEntity>,
    ) -> Result<(), FeatureError> {
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("directionOneEntity"));
        };
        if matches!(entity, RectangularDirectionEntity::ExistingPattern(_)) {
            self.direction_two_entity = None;
        }
        self.direction_one_entity = Some(entity);
        Ok(())
    }

    /// `directionTwoEntity` (get, §4.5): null while unset (or after a null
    /// `setDirectionTwo` — the default second direction applies). While a
    /// pattern feature is direction one, this returns that same feature.
    #[must_use]
    pub const fn direction_two_entity(&self) -> Option<RectangularDirectionEntity> {
        if let Some(RectangularDirectionEntity::ExistingPattern(id)) = self.direction_one_entity {
            return Some(RectangularDirectionEntity::ExistingPattern(id));
        }
        self.direction_two_entity
    }

    /// `directionTwoEntity` (set, §4.5): null resets direction two to the
    /// default second direction. A pattern feature is only ever direction
    /// one: it moves into the direction-one slot and direction two is cleared.
    pub const fn set_direction_two_entity(&mut self, entity: Option<RectangularDirectionEntity>) {
        if let Some(RectangularDirectionEntity::ExistingPattern(id)) = entity {
            self.direction_one_entity = Some(RectangularDirectionEntity::ExistingPattern(id));
            self.direction_two_entity = None;
        } else {
            self.direction_two_entity = entity;
        }
    }

    /// `directionOne` (get, §4.5): the world-space unit vector of direction
    /// one, resolved from the direction entities and the geometry `comp`
    /// holds; `None` when that geometry is not registered.
    ///
    /// # Errors
    /// Code 2 while direction one is unset or when a direction has zero
    /// length; code 3 when both directions are set and one is not an edge,
    /// axis or sketch line.
    pub fn direction_one(&self, comp: &Component) -> Result<Option<Vector3D>, FeatureError> {
        resolve_directions(comp, self.direction_one_entity, self.direction_two_entity)
            .map(|(one, _)| one)
    }

    /// `directionTwo` (get, §4.5): the world-space unit vector of direction
    /// two, by the default rule when direction two is unset; `None` when the
    /// geometry is not registered.
    ///
    /// # Errors
    /// As [`Self::direction_one`].
    pub fn direction_two(&self, comp: &Component) -> Result<Option<Vector3D>, FeatureError> {
        resolve_directions(comp, self.direction_one_entity, self.direction_two_entity)
            .map(|(_, two)| two)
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
    /// (§4.5): defines all of direction two in one call and always returns
    /// true. Null values are stored as null (`add` then uses count 3 and
    /// distance 0); the entity follows the `directionTwoEntity` setter.
    pub fn set_direction_two(
        &mut self,
        direction_two_entity: Option<RectangularDirectionEntity>,
        quantity_two: Option<ValueInput>,
        distance_two: Option<ValueInput>,
    ) -> bool {
        self.set_direction_two_entity(direction_two_entity);
        self.quantity_two = quantity_two;
        self.distance_two = distance_two;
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
    /// The direction vectors resolved at `add`: `None` when the direction
    /// geometry is not registered.
    direction_one_vector: Option<Vector3D>,
    direction_two_vector: Option<Vector3D>,
    /// The role parameters (`countU`, `CountV`, `uSpaceDistance`,
    /// `vSpaceDistance`), in allocation order.
    param_ids: Vec<crate::parameter::ParamId>,
    /// The (quantityOne, quantityTwo) grids the pattern has had, oldest first.
    grid_history: Vec<(u64, u64)>,
    /// The bodies at the feature's timeline position.
    inputs: crate::body_ops::InputSnapshot,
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
            grid_history: vec![(grid_count(quantity_one), grid_count(quantity_two))],
            inputs: crate::body_ops::InputSnapshot::default(),
        }
    }

    /// The element grid of the pattern, its elements parented to `parent`.
    pub(crate) fn grid(&self, parent: FeatureId) -> GridElements {
        let step = |v: Option<Vector3D>, distance: f64, count: i64, symmetric: bool| {
            let s = if symmetric {
                Self::symmetric_instance_spacing(distance, count, self.pattern_distance_type)
            } else {
                Self::instance_spacing(distance, count, self.pattern_distance_type)
            };
            v.map(|v| [v.x * s, v.y * s, v.z * s])
        };
        let steps = step(
            self.direction_one_vector,
            self.distance_one,
            self.quantity_one,
            self.is_symmetric_in_direction_one,
        )
        .zip(step(
            self.direction_two_vector,
            self.distance_two,
            self.quantity_two,
            self.is_symmetric_in_direction_two,
        ));
        GridElements {
            parent,
            history: self.grid_history.clone(),
            suppressed: self.suppressed_element_ids.clone(),
            steps,
            symmetric: (
                self.is_symmetric_in_direction_one,
                self.is_symmetric_in_direction_two,
            ),
        }
    }

    /// The placements of the elements other than the source, in element
    /// list order, without the suppressed ones; `None` when the directions
    /// do not resolve.
    fn placements(&self, parent: FeatureId) -> Option<Vec<crate::copy_ops::Placement>> {
        let elements = PatternElements::grid(self.grid(parent));
        let mut out = Vec::new();
        for element in elements.iter() {
            if element.is_identity_transform() || element.is_suppressed() {
                continue;
            }
            out.push(crate::copy_ops::Placement::Rigid(element.transform()?));
        }
        Some(out)
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The per-instance spacing of a symmetric direction: with the extent
    /// distance type the distance spans the longer side, so the value is
    /// `distance / ⌊count / 2⌋`; with the spacing type it is the distance
    /// itself; it is 0 whenever the count is below 2.
    #[must_use]
    pub fn symmetric_instance_spacing(
        distance: f64,
        count: i64,
        distance_type: PatternDistanceType,
    ) -> f64 {
        if count < 2 {
            0.0
        } else if matches!(
            distance_type,
            PatternDistanceType::ExtentPatternDistanceType
        ) {
            distance / (count / 2) as f64
        } else {
            distance
        }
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

    /// The direction-one vector (§4.5) stored at `add`: null when the direction
    /// geometry is not registered.
    #[must_use]
    pub const fn direction_one_vector(&self) -> Option<Vector3D> {
        self.direction_one_vector
    }

    /// The direction-two vector (§4.5) stored at `add`: null when the direction
    /// geometry is not registered.
    #[must_use]
    pub const fn direction_two_vector(&self) -> Option<Vector3D> {
        self.direction_two_vector
    }

    /// Stores the resolved direction vectors.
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

/// The rectangular-pattern role parameters, in allocation order: the two
/// counts, then the two spacings (lengths).
const RECTANGULAR_PATTERN_ROLES: &[&str] =
    &["countU", "CountV", "uSpaceDistance", "vSpaceDistance"];

// ---------------------------------------------------------------------------
// Direction resolution (§4.5)
// ---------------------------------------------------------------------------

/// A direction entity read as a line: the point it starts from and its
/// direction (not normalised).
#[derive(Clone, Copy, Debug)]
struct DirectionLine {
    origin: Point3,
    direction: Vector3,
}

impl DirectionLine {
    /// The distance from `point` to the infinite line.
    fn distance_to(&self, point: Point3) -> f64 {
        let w = point - self.origin;
        match self.direction.try_normalized() {
            Some(d) => (w - d * w.dot(d)).length(),
            None => w.length(),
        }
    }

    /// The point the line ends at (its origin plus its direction).
    fn end(&self) -> Point3 {
        self.origin + self.direction
    }
}

/// The failure of a direction that is not straight or has no length.
const NOT_A_DIRECTION: FeatureError =
    FeatureError::InternalValidation("a pattern direction has no straight, non-zero direction");

/// The line a direction entity reads as: an edge in the sense of its first
/// co-edge, an axis as its infinite line, a sketch line from start to end.
/// `None` when the geometry is not registered (and for a pattern feature,
/// which lends its stored vectors instead).
fn entity_line(
    comp: &Component,
    entity: RectangularDirectionEntity,
) -> Result<Option<DirectionLine>, FeatureError> {
    match entity {
        RectangularDirectionEntity::BRepEdge(edge) => {
            let Some((_, body)) = comp.edge_owner(edge) else {
                return Ok(None);
            };
            let topo = body.topology();
            let Some(e) = topo.edge(edge) else {
                return Ok(None);
            };
            if !matches!(e.curve, Some(Curve3D::Line(_) | Curve3D::InfiniteLine(_))) {
                return Err(NOT_A_DIRECTION);
            }
            let (Some(start), Some(end)) = (topo.vertex(e.start), topo.vertex(e.end)) else {
                return Ok(None);
            };
            let forward = topo
                .edge_coedges(edge)
                .first()
                .and_then(|c| topo.coedge(*c))
                .is_none_or(|c| c.forward);
            let (from, to) = if forward {
                (start.point, end.point)
            } else {
                (end.point, start.point)
            };
            Ok(Some(DirectionLine {
                origin: from,
                direction: to - from,
            }))
        }
        RectangularDirectionEntity::ConstructionAxis(axis) => {
            Ok(comp.axis_geometry(axis).map(|line| DirectionLine {
                origin: line.origin(),
                direction: line.direction(),
            }))
        }
        RectangularDirectionEntity::SketchLine(curve) => {
            let Some(geometry) = crate::paths::registered_curve(&PathEntity::SketchCurve(curve))
            else {
                return Ok(None);
            };
            if !matches!(geometry, Curve3D::Line(_)) {
                return Err(NOT_A_DIRECTION);
            }
            let Ok((Some(start), Some(end))) = geometry.end_points() else {
                return Err(NOT_A_DIRECTION);
            };
            Ok(Some(DirectionLine {
                origin: start,
                direction: end - start,
            }))
        }
        RectangularDirectionEntity::ExistingPattern(_) => Ok(None),
    }
}

/// The unit vector of a direction; code 2 for a zero-length one.
fn unit(direction: Vector3) -> Result<Vector3, FeatureError> {
    direction.try_normalized().ok_or(NOT_A_DIRECTION)
}

/// The fallback perpendicular of a direction: (−y, x, 0) when x or y is at
/// least 1/64 in size, otherwise (z, 0, −x), falling back to (−y, x, 0) when
/// that has no length; normalised.
fn fallback_perpendicular(d: Vector3) -> Vector3 {
    const SMALL: f64 = 1.0 / 64.0;
    let in_plane = Vector3::new(-d.y, d.x, 0.0);
    let candidate = if d.x.abs() >= SMALL || d.y.abs() >= SMALL {
        in_plane
    } else {
        Vector3::new(d.z, 0.0, -d.x)
    };
    let candidate = if candidate.try_normalized().is_some() {
        candidate
    } else {
        in_plane
    };
    candidate.try_normalized().unwrap_or(candidate)
}

/// The default direction two for the unit direction one `d1`: an adjacent
/// planar face of `edge` whose normal is perpendicular to `d1`, then an
/// adjacent cylinder or cone whose axis is, then a registered work plane whose
/// normal is (each giving `d1 ×` that vector), then the fallback
/// perpendicular.
fn default_direction_two(comp: &Component, edge: Option<EdgeId>, d1: Vector3) -> Vector3 {
    let across = |v: Vector3| {
        v.try_normalized()
            .filter(|n| n.is_perpendicular_to_with(d1, Tolerance::GLOBAL))
            .and_then(|n| d1.cross(n).try_normalized())
    };
    if let Some(edge) = edge
        && let Some((_, body)) = comp.edge_owner(edge)
    {
        let topo = body.topology();
        let surfaces: Vec<&Surface> = topo
            .edge_faces(edge)
            .into_iter()
            .filter_map(|f| topo.face(f).map(|face| &face.surface))
            .collect();
        let planar = surfaces.iter().find_map(|s| match s {
            Surface::Plane(plane) => across(plane.normal()),
            _ => None,
        });
        if let Some(v) = planar {
            return v;
        }
        let axial = surfaces.iter().find_map(|s| match s {
            Surface::Cylinder(c) => across(c.axis()),
            Surface::Cone(c) => across(c.axis()),
            _ => None,
        });
        if let Some(v) = axial {
            return v;
        }
    }
    if let Some(v) = comp
        .plane_geometries_by_id()
        .into_iter()
        .find_map(|(_, plane)| across(plane.normal()))
    {
        return v;
    }
    fallback_perpendicular(d1)
}

/// The two directions a pattern feature used as direction one lends: its own
/// stored directions. When its first direction spans nothing (spacing ×
/// (count − 1) is zero) its second direction becomes direction one; when the
/// direction it lends as direction two spans nothing, the default rule
/// applies.
fn pattern_directions(comp: &Component, pattern: FeatureId) -> (Option<Vector3>, Option<Vector3>) {
    let Some(state) = comp.rectangular_pattern_state(pattern) else {
        return (None, None);
    };
    let extent = |distance: f64, count: i64| {
        RectangularPatternState::instance_spacing(distance, count, state.pattern_distance_type)
            * (count - 1) as f64
    };
    let to_vector = |v: Vector3D| Vector3::new(v.x, v.y, v.z);
    let u = state.direction_one_vector.map(to_vector);
    let v = state.direction_two_vector.map(to_vector);
    let u_spans = extent(state.distance_one, state.quantity_one) != 0.0;
    let v_spans = extent(state.distance_two, state.quantity_two) != 0.0;
    let one = if u_spans { u } else { v };
    let two = match one {
        Some(_) if u_spans && v_spans => v,
        Some(d1) => Some(default_direction_two(comp, None, d1)),
        None => None,
    };
    (one, two)
}

/// Resolves `directionOne` and `directionTwo` in world space (§4.5).
///
/// # Errors
/// Code 2 while direction one is unset, or for a direction that is not
/// straight or has no length; code 3 when both are set and direction two is a
/// pattern feature.
fn resolve_directions(
    comp: &Component,
    one: Option<RectangularDirectionEntity>,
    two: Option<RectangularDirectionEntity>,
) -> Result<(Option<Vector3D>, Option<Vector3D>), FeatureError> {
    let to_3d = |v: Vector3| Vector3D {
        x: v.x,
        y: v.y,
        z: v.z,
    };
    let Some(one) = one else {
        return Err(FeatureError::InternalValidation(
            "the pattern has no first direction",
        ));
    };
    if let RectangularDirectionEntity::ExistingPattern(pattern) = one {
        let (a, b) = pattern_directions(comp, pattern);
        return Ok((a.map(to_3d), b.map(to_3d)));
    }
    let edge_of = |entity: RectangularDirectionEntity| match entity {
        RectangularDirectionEntity::BRepEdge(edge) => Some(edge),
        _ => None,
    };
    let Some(two) = two else {
        let Some(line) = entity_line(comp, one)? else {
            return Ok((None, None));
        };
        let d1 = unit(line.direction)?;
        let d2 = default_direction_two(comp, edge_of(one), d1);
        return Ok((Some(to_3d(d1)), Some(to_3d(d2))));
    };
    if matches!(two, RectangularDirectionEntity::ExistingPattern(_)) {
        return Err(FeatureError::InvalidArgument("directionTwoEntity"));
    }
    let line_one = entity_line(comp, one)?;
    let line_two = entity_line(comp, two)?;
    // A sketch line points away from the other entity's line: it is reversed
    // when its start is farther than its end from that line.
    let oriented = |entity: RectangularDirectionEntity,
                    line: Option<DirectionLine>,
                    other: Option<DirectionLine>|
     -> Result<Option<Vector3>, FeatureError> {
        let Some(line) = line else {
            return Ok(None);
        };
        let d = unit(line.direction)?;
        let reversed = matches!(entity, RectangularDirectionEntity::SketchLine(_))
            && other.is_some_and(|o| o.distance_to(line.origin) > o.distance_to(line.end()));
        Ok(Some(if reversed { -d } else { d }))
    };
    let d1 = oriented(one, line_one, line_two)?;
    let mut d2 = oriented(two, line_two, line_one)?;
    if let (Some(a), Some(b)) = (d1, d2)
        && a.is_parallel_to_with(b, Tolerance::GLOBAL)
    {
        d2 = Some(fallback_perpendicular(a));
    }
    Ok((d1.map(to_3d), d2.map(to_3d)))
}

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
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    check_add_entities(&input.input_entities)?;
    // §3.5: a removed body or occurrence is absent (code 3).
    check_removed_entities(comp, &input.input_entities)?;

    // The request values: `distanceOne` is read before `quantityOne`, and an
    // unset one fails with code 2. Direction two never set takes count 3 and
    // distance 0 (three coincident rows).
    let Some(distance_one_input) = &input.distance_one else {
        return Err(FeatureError::InternalValidation(
            "distanceOne is unset, so the pattern cannot be created",
        ));
    };
    let Some(quantity_one_input) = &input.quantity_one else {
        return Err(FeatureError::InternalValidation(
            "quantityOne is unset, so the pattern cannot be created",
        ));
    };
    let distance_one = evaluate_distance(comp, distance_one_input)?;
    let quantity_one = evaluate_quantity(comp, quantity_one_input)?;
    let quantity_two = match &input.quantity_two {
        Some(q) => evaluate_quantity(comp, q)?,
        None => 3,
    };
    let distance_two = match &input.distance_two {
        Some(d) => evaluate_distance(comp, d)?,
        None => 0.0,
    };

    // The directions resolve from the registered geometry; a direction that
    // cannot be read leaves no stored vector.
    let directions =
        resolve_directions(comp, input.direction_one_entity, input.direction_two_entity)
            .unwrap_or((None, None));
    if let [entity] = input.input_entities.as_slice()
        && entity.is_construction()
    {
        check_construction_geometry(
            comp,
            *entity,
            [
                (quantity_one, distance_one, directions.0),
                (quantity_two, distance_two, directions.1),
            ],
            input.pattern_distance_type,
        )?;
    }

    // The pattern runs as part of the creation (parametric designs, where it
    // has a state): a pattern whose geometry cannot be built fails the add
    // and leaves no feature behind.
    let mut planned = None;
    if comp.is_parametric_component() {
        let mut state = RectangularPatternState::new(
            input,
            quantity_one,
            distance_one,
            quantity_two,
            distance_two,
        );
        state.set_direction_vectors(directions.0, directions.1);
        state.inputs = crate::body_ops::InputSnapshot::capture_all(comp);
        let name = comp.next_feature_name(FeatureClass::RectangularPattern);
        planned = plan_rectangular(comp, &state, &name)?;
    }

    // The request executes: the role parameters are allocated in the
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
        // Each role parameter carries its input: the two counts, then the
        // two distances (direction two's defaults when never set).
        let values = [
            quantity_one_input.clone(),
            input.quantity_two.clone().unwrap_or(ValueInput::Real(3.0)),
            distance_one_input.clone(),
            input.distance_two.clone().unwrap_or(ValueInput::Real(0.0)),
        ];
        for (param, value) in param_ids.iter().zip(values.iter()) {
            comp.write_value(*param, value);
        }
        state.set_param_ids(param_ids);
        state.set_direction_vectors(directions.0, directions.1);
        state.inputs = crate::body_ops::InputSnapshot::capture_all(comp);
        comp.set_rectangular_pattern_state(id, state);
        if let Some(outcome) = planned {
            crate::body_ops::apply_outcome(
                comp,
                id,
                outcome,
                crate::feature::FeatureHealthState::HealthyFeatureHealthState,
                String::new(),
            )?;
        }
    }

    Ok(id)
}

/// The inputs of a pattern as copy inputs (occurrences and construction
/// geometry place no bodies).
fn copy_inputs(entities: &[RectangularPatternEntity]) -> Vec<crate::copy_ops::CopyInput> {
    use crate::copy_ops::CopyInput;
    entities
        .iter()
        .filter_map(|e| match e {
            RectangularPatternEntity::BRepBody(b) => Some(CopyInput::Body(*b)),
            RectangularPatternEntity::Feature(f) => Some(CopyInput::Feature(*f)),
            RectangularPatternEntity::BRepFace(f) => Some(CopyInput::Face(*f)),
            _ => None,
        })
        .collect()
}

/// The rectangular pattern compute: the inputs copied or replayed at every
/// element but the source. `None` when the directions or the inputs do not
/// resolve (the handle-only model).
///
/// # Errors
/// As [`crate::copy_ops::plan_copies`].
fn plan_rectangular(
    comp: &Component,
    state: &RectangularPatternState,
    name: &str,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    let parent = FeatureId(comp.id(), u64::MAX);
    let Some(placements) = state.placements(parent) else {
        return Ok(None);
    };
    crate::copy_ops::plan_copies(
        comp,
        &state.inputs,
        &copy_inputs(&state.input_entities),
        placements.into_iter().map(Ok),
        name,
    )
}

/// Recomputes a rectangular pattern after an edit: the captured inputs are
/// put back and the pattern runs again; a pattern that no longer builds is
/// marked failed.
pub(crate) fn recompute_rectangular(comp: &mut Component, id: FeatureId) {
    let Some(state) = comp.rectangular_pattern_state(id).cloned() else {
        return;
    };
    if state.inputs.is_empty() {
        return;
    }
    state.inputs.restore(comp, id);
    let name = comp
        .feature(id)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    match plan_rectangular(comp, &state, &name) {
        Ok(Some(outcome)) => {
            let _ = crate::body_ops::apply_outcome(
                comp,
                id,
                outcome,
                crate::feature::FeatureHealthState::HealthyFeatureHealthState,
                String::new(),
            );
        }
        Ok(None) => {}
        Err(err) => {
            comp.set_result_bodies(id, Vec::new());
            if let Some(f) = comp.feature_mut(id) {
                f.compute_health = crate::feature::FeatureHealthState::ErrorFeatureHealthState;
                f.error_or_warning_message = err.message();
            }
        }
    }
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
        check_construction_count(&input_entities)?;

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

    /// `directionOne` (get, §4.5): the unit vector stored at `add`; null for a
    /// direct feature or when the direction geometry was not registered.
    #[must_use]
    pub fn direction_one(&self) -> Option<Vector3D> {
        self.state().and_then(|s| s.direction_one_vector)
    }

    /// `directionTwo` (get, §4.5): the unit vector stored at `add`; null for a
    /// direct feature or when the direction geometry was not registered.
    #[must_use]
    pub fn direction_two(&self) -> Option<Vector3D> {
        self.state().and_then(|s| s.direction_two_vector)
    }

    /// `quantityOne -> ModelParameter` (§4.5): **null when non-parametric**.
    /// Role `countU`.
    #[must_use]
    pub fn quantity_one_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("countU")
    }

    /// `quantityTwo -> ModelParameter` (§4.5): **null when non-parametric**.
    /// Role `CountV`.
    #[must_use]
    pub fn quantity_two_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("CountV")
    }

    /// `distanceOne -> ModelParameter` (§4.5): **null when non-parametric**. A
    /// negative value reverses direction. Role `uSpaceDistance`.
    #[must_use]
    pub fn distance_one_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("uSpaceDistance")
    }

    /// `distanceTwo -> ModelParameter` (§4.5): **null when non-parametric**. A
    /// negative value reverses direction. Role `vSpaceDistance`.
    #[must_use]
    pub fn distance_two_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("vSpaceDistance")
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
        Some(PatternElements::grid(state.grid(self.feature)))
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
        check_construction_count(&entities)?;
        check_add_entities(&entities)?;
        check_removed_entities(comp, &entities)?;
        if let Some(s) = comp.rectangular_pattern_state_mut(feature) {
            s.input_entities = entities;
        }
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        recompute_rectangular(comp, feature);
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
        input.set_direction_two(
            None,
            Some(ValueInput::Real(2.0)),
            Some(ValueInput::Real(1.0)),
        );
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
        // Direction one is unset: reading either vector is code 2.
        let comp = Component::new();
        let err = input.direction_one(&comp).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        let err = input.direction_two(&comp).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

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
        // A mixed-kind list passes create_input_raw: the type check runs at add.
        let mixed = vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::BRepBody(BodyId::new(0)),
        ];
        RectangularPatternFeatures::create_input_raw(
            Some(mixed),
            Some(direction_one()),
            Some(ValueInput::Real(3.0)),
            Some(ValueInput::Real(2.0)),
            0,
        )
        .unwrap();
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
        assert_eq!(role_units("CountV"), "");
        assert_eq!(role_units("uSpaceDistance"), "cm");
        assert_eq!(role_units("vSpaceDistance"), "cm");
    }

    #[test]
    fn set_direction_two_defines_all_of_direction_two() {
        let mut input = RectangularPatternFeatureInput::new();
        // §4.5: setDirectionTwo defines all of direction two in one call and
        // always returns true.
        assert!(input.set_direction_two(
            Some(direction_one()),
            Some(ValueInput::Real(2.0)),
            Some(ValueInput::Real(1.0))
        ));
        assert_eq!(input.direction_two_entity(), Some(direction_one()));
        assert_eq!(input.quantity_two(), Some(ValueInput::Real(2.0)));
        assert_eq!(input.distance_two(), Some(ValueInput::Real(1.0)));
        // A null entity resets direction two to the default (§4.5).
        input.set_direction_two(
            None,
            Some(ValueInput::Real(2.0)),
            Some(ValueInput::Real(1.0)),
        );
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
        // two counts first, then the two spacings.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 4);
        assert_eq!(f.class(), FeatureClass::RectangularPattern);
        let roles: Vec<&str> = f
            .parameters()
            .iter()
            .filter_map(|pid| comp.param(*pid))
            .map(|p| p.role())
            .collect();
        assert_eq!(
            roles,
            vec!["countU", "CountV", "uSpaceDistance", "vSpaceDistance"]
        );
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
                .is_some_and(|p| p.role() == "CountV")
        );
        assert!(
            feature
                .distance_one_param()
                .is_some_and(|p| p.role() == "uSpaceDistance")
        );
        assert!(
            feature
                .distance_two_param()
                .is_some_and(|p| p.role() == "vSpaceDistance")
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
    fn add_evaluates_expression_members() {
        // An expression member is evaluated; its parameter keeps the text.
        let mut comp = Component::new();
        let mut input = full_input();
        input.set_quantity_one(ValueInput::Expression("3 + 1".to_owned()));
        input.set_distance_one(ValueInput::Expression("2 cm".to_owned()));
        let id = add_rectangular_pattern(&mut comp, &input).unwrap();
        let state = comp.rectangular_pattern_state(id).unwrap();
        assert_eq!(state.quantity_one(), 4);
        assert!((state.distance_one() - 2.0).abs() < 1e-12);
        let count_u = comp.feature(id).unwrap().parameters()[0];
        assert_eq!(comp.param(count_u).unwrap().expression(), "3 + 1");
        // An expression that does not evaluate fails with code 3.
        let mut input = full_input();
        input.set_quantity_one(ValueInput::Expression("3 +".to_owned()));
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(RectangularPatternFeatures::new(&comp).count(), 1);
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
        // An empty collection is an internal failure (code 2).
        let mut input = full_input();
        input.input_entities.clear();
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InternalValidation(_)));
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
    fn a_construction_plane_needs_a_direction_off_the_plane() {
        let mut comp = Component::new();
        let plane = PlaneId(0);
        comp.register_plane_geometry(
            plane,
            cw_geom::Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap(),
        );
        let axis = |n: u64, d: Vector3| {
            let id = ConstructionAxisId(crate::component::ComponentId::NULL, n);
            (
                id,
                cw_geom::InfiniteLine3D::create(Point3::new(0.0, 0.0, 0.0), d).unwrap(),
            )
        };
        let (along_x, x_line) = axis(1, Vector3::new(1.0, 0.0, 0.0));
        let (along_z, z_line) = axis(2, Vector3::new(0.0, 0.0, 1.0));
        comp.register_axis_geometry(along_x, x_line);
        comp.register_axis_geometry(along_z, z_line);
        let input_for = |axis: ConstructionAxisId, count: f64| {
            RectangularPatternFeatures::create_input_raw(
                Some(vec![RectangularPatternEntity::ConstructionPlane(plane)]),
                Some(RectangularDirectionEntity::ConstructionAxis(axis)),
                Some(ValueInput::Real(count)),
                Some(ValueInput::Real(2.0)),
                0,
            )
            .unwrap()
        };
        // A direction in the plane would make coplanar copies.
        let err = add_rectangular_pattern(&mut comp, &input_for(along_x, 3.0)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A single copy, or a direction along the normal, passes.
        add_rectangular_pattern(&mut comp, &input_for(along_x, 1.0)).unwrap();
        add_rectangular_pattern(&mut comp, &input_for(along_z, 3.0)).unwrap();
        // Two entities with construction geometry fail at the setter.
        let mut input = input_for(along_z, 3.0);
        let two = vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::ConstructionPlane(plane),
        ];
        let err = input.set_input_entities(Some(two.clone())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.input_entities(), two.as_slice());
    }

    #[test]
    fn a_huge_grid_stays_readable() {
        // A count clamps into the 32-bit range, and the element view
        // allocates nothing per read, so a huge grid stays readable.
        let mut comp = Component::new();
        let mut input = full_input();
        input.set_quantity_one(ValueInput::Real(1e18));
        input.set_direction_two(
            None,
            Some(ValueInput::Real(1e18)),
            Some(ValueInput::Real(1.0)),
        );
        add_rectangular_pattern(&mut comp, &input).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        let max = i32::MAX as usize;
        assert_eq!(elements.count(), max * max);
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
        assert!(view.item_by_name("R-Pattern9999").is_none());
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
