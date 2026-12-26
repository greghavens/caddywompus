//! The path pattern feature family (M-Z §4.4): the `PathPatternFeatures`
//! collection, the `PathPatternFeatureInput` request builder and the
//! `PathPatternFeature` readback surface, modelled on the settled §4.4 ground
//! truth.
//!
//! Settled facts modelled here:
//! - §4.1 input-entity rules (shared by all pattern and mirror features): the
//!   collection holds BRepFace, PartFeature (any Feature), BRepBody or
//!   Occurrence objects and every entry must be the same type; or
//!   ConstructionPoint, ConstructionAxis or ConstructionPlane may be used
//!   instead, but then the collection must hold **exactly one** entry. The
//!   same-kind validation runs in `createInput` (the §9.1 circular-pattern
//!   precedent) and in the `inputEntities` feature setter.
//! - §4.4 `createInput(inputEntities, path, quantity, distance,
//!   patternDistanceType)` fails with code 3 when
//!   `inputEntities`, `path`, `quantity` or `distance` is null — in that
//!   argument order.
//! - §4.4 `PatternDistanceType` (enum table): `ExtentPatternDistanceType=0`
//!   (the total length of the pattern), `SpacingPatternDistanceType=1` (the
//!   spacing between elements). The input constructor's default is taken
//!   **from createInput** (§4.4's table); the model initialises it to
//!   `ExtentPatternDistanceType` and `createInput` overrides it.
//! - §4.4 `startPoint` is the fraction of total arc length (0 is the path
//!   start, 1 is the path end); default 0.0 (the constructor). The
//!   input setter accepts `0 <= value <= 1` and fails with code 3
//!   otherwise — **no clamping**.
//! - §4.4 endpoint rule (round 3, creation helper): `add` fails
//!   with code 3 when `startPoint` is exactly 0 and `isFlipDirection` is true,
//!   or `startPoint` is exactly 1 and `isFlipDirection` is false (a pattern
//!   that would run off the path end); every other combination in [0, 1] is
//!   passed on. §22.1 run 35 confirms the second combination ("At 1 with
//!   default flip, code 3").
//! - §4.4 `quantity` includes the seed (§22.1). The constructor leaves
//!   `quantity` and `distance` unset. The setters evaluate at once: the
//!   quantity as a unitless value (a real as given, an expression that may
//!   name parameters) rounded half away from zero, the distance in cm (an
//!   expression in the document's default length unit). A count below 1, a
//!   negative distance or a failed expression fails the setter with code 3.
//! - `add` checks in order: the target base feature, the endpoint rule (3),
//!   an empty entity list (2), mixed kinds (3), an unset quantity or distance
//!   (2), a count below 2 (2), an empty path (2). The path is used as given;
//!   the connection of its curves is not checked.
//! - §4.4 `PathPatternFeatureInput` defaults: `isFlipDirection`, `isSymmetric`
//!   and `isOrientationAlongPath` all false (the constructor clears the
//!   flag; `createInput` does not set `isOrientationAlongPath`),
//!   `patternComputeOption` **AdjustPatternCompute** (2, the shared pattern-input
//!   constructor); `targetBaseFeature` null.
//! - §4.4 `PathPatternFeature` (all setters need rollTo): `inputEntities`,
//!   `path`, `startPoint`, `isFlipDirection`, `patternDistanceType`,
//!   `isSymmetric`, `isOrientationAlongPath`, `suppressedElementsIds` and
//!   `patternComputeOption` are RW; `quantity` and `distance` are
//!   **ModelParameters, null when non-parametric**; `patternElements` is a
//!   `PatternElements` (§4.6); `resultFeatures` is **null when parametric**
//!   (the shared pattern implementation
//!   returns null for every parametric pattern); `patternEntityType` is a
//!   `PatternEntityTypes`.
//! - The path-pattern role parameters are `countU` (the quantity, keeping its
//!   expression text with the rounded count) then `PathPatternDelta` (the
//!   evaluated distance, a length).
//! - §6.3 state pattern: the state readbacks return null for a direct feature;
//!   the role parameters are allocated on both design kinds (the shared add
//!   body allocates them), but `quantity`/`distance` read null on a direct
//!   design per §4.4 ("null when non-parametric").

use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::{PatternComputeOptions, PatternEntityTypes};
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::{ConstructionPointId, Path};
use crate::parameter::ModelParameter;
use crate::pattern_elements::PatternElements;
use crate::sweep::ConstructionAxisId;

/// The default `startPoint` the input constructor stores: 0.0 — the path start
/// (§4.4, the input constructor).
pub const DEFAULT_START_POINT: f64 = 0.0;

/// The pattern distance types (§4.4, enum table):
/// `ExtentPatternDistanceType=0` — the total length of the pattern;
/// `SpacingPatternDistanceType=1` — the spacing between elements. The type does
/// not exist in the crate before this family; the values follow the shared enum
/// table (`features-m-z.md` line 230, `design-structure.md` line 3431).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PatternDistanceType {
    /// `ExtentPatternDistanceType` (0) — the total length of the pattern.
    ExtentPatternDistanceType = 0,
    /// `SpacingPatternDistanceType` (1) — the spacing between elements.
    SpacingPatternDistanceType = 1,
}

impl PatternDistanceType {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The range check (§4.4): only 0 and 1 exist; the setter (as
    /// settled for the sibling rectangular family) accepts 0/1 only.
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        value >= 0 && value <= 1
    }
}

/// One input entity of a path pattern (§4.1/§4.4): all entities must be one
/// kind — BRepFace, Feature, BRepBody or Occurrence — mixed kinds are rejected;
/// or exactly one construction entity (ConstructionPoint, ConstructionAxis or
/// ConstructionPlane).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PathPatternEntity {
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

impl PathPatternEntity {
    /// The kind discriminator the same-kind rule compares (§4.1): `"face"`,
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

    /// The `patternEntityType` this entity reports (§4.4, §4.6).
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

// ---------------------------------------------------------------------------
// The request builder (§4.4)
// ---------------------------------------------------------------------------

/// The path pattern request builder (§4.4): the input entities, the path, the
/// quantity (includes the seed, §22.1), the distance, the
/// distance type, the start fraction, the flip/symmetry/orientation flags, the
/// compute option and the target base feature.
///
/// Defaults (§4.4): `startPoint` 0.0, `isFlipDirection`/`isSymmetric`/
/// `isOrientationAlongPath` false, `patternComputeOption` AdjustPatternCompute
/// (2); `targetBaseFeature` null. §4.4's table lists **no default** for
/// `quantity`/`distance`: the constructor leaves them unset and `add` fails
/// with code 2 while either is unset.
#[derive(Clone, Debug)]
pub struct PathPatternFeatureInput {
    /// `inputEntities` (§4.1/§4.4): all one kind, or exactly one construction
    /// entity.
    pub(crate) input_entities: Vec<PathPatternEntity>,
    /// `path` (§4.4): an ordered chain of connected sketch curves and/or BRep
    /// edges. `createInput` requires it non-null; the constructor leaves it
    /// empty.
    pub(crate) path: Path,
    /// `quantity` (§4.4): the element count, **including the seed** (§22.1).
    /// Unset in the constructor (§4.4 lists no default).
    pub(crate) quantity: Option<ValueInput>,
    /// `distance` (§4.4): never negative. Unset in the constructor.
    pub(crate) distance: Option<ValueInput>,
    /// `patternDistanceType` (§4.4): the default is taken **from createInput**;
    /// the constructor initialises `ExtentPatternDistanceType` and
    /// `createInput` overrides it.
    pub(crate) pattern_distance_type: PatternDistanceType,
    /// `startPoint` (§4.4): the fraction of total arc length, 0..1; default
    /// 0.0. Outside [0, 1] the setter fails with code 3 (no clamping).
    pub(crate) start_point: f64,
    /// `isFlipDirection` (§4.4): default false.
    pub(crate) is_flip_direction: bool,
    /// `isSymmetric` (§4.4): default false.
    pub(crate) is_symmetric: bool,
    /// `isOrientationAlongPath` (§4.4): default false — true means instances
    /// follow the path tangent. The constructor zeroes the byte the getter
    /// reads; `createInput` does not set it.
    pub(crate) is_orientation_along_path: bool,
    /// `patternComputeOption` (§4.4): default AdjustPatternCompute (2).
    pub(crate) pattern_compute_option: PatternComputeOptions,
    /// `targetBaseFeature` (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl Default for PathPatternFeatureInput {
    fn default() -> Self {
        Self {
            input_entities: Vec::new(),
            path: Path::new(),
            quantity: None,
            distance: None,
            pattern_distance_type: PatternDistanceType::ExtentPatternDistanceType,
            start_point: DEFAULT_START_POINT,
            is_flip_direction: false,
            is_symmetric: false,
            is_orientation_along_path: false,
            pattern_compute_option: PatternComputeOptions::AdjustPatternCompute,
            target_base_feature: None,
        }
    }
}

impl PathPatternFeatureInput {
    /// A fresh input with the §4.4 constructor defaults.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `inputEntities` (get, §4.1/§4.4).
    #[must_use]
    pub fn input_entities(&self) -> &[PathPatternEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set, §4.1/§4.4): a null list fails with code 3 (§24.7
    /// general rule); the same-kind validation runs (§4.1).
    pub fn set_input_entities(
        &mut self,
        entities: Option<Vec<PathPatternEntity>>,
    ) -> Result<(), FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        validate_path_pattern_entity_kinds(&entities)?;
        self.input_entities = entities;
        Ok(())
    }

    /// `path` (get, §4.4).
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// `path` (set, §4.4): a null path fails with code 3.
    pub fn set_path(&mut self, path: Option<Path>) -> Result<(), FeatureError> {
        let Some(path) = path else {
            return Err(FeatureError::NullArgument("path"));
        };
        self.path = path;
        Ok(())
    }

    /// `quantity` (get, §4.4): the element count, including the seed. Reading
    /// it while it is **unset** (the constructor leaves it unset) fails with
    /// code 2.
    pub fn quantity(&self) -> Result<ValueInput, FeatureError> {
        match &self.quantity {
            Some(quantity) => Ok(quantity.clone()),
            None => Err(FeatureError::InternalValidation(
                "the path pattern quantity is unset",
            )),
        }
    }

    /// `quantity` (set, §4.4): evaluated at once — a real as given, an
    /// expression as a unitless value that may name parameters — and rounded
    /// half away from zero. A count below 1, or an expression that fails or
    /// carries a unit, fails with code 3 and keeps the previous value.
    pub fn set_quantity(
        &mut self,
        comp: &Component,
        quantity: ValueInput,
    ) -> Result<(), FeatureError> {
        if evaluate_quantity(comp, &quantity)? < 1 {
            return Err(FeatureError::InvalidArgument("quantity"));
        }
        self.quantity = Some(quantity);
        Ok(())
    }

    /// `distance` (get, §4.4). Reading it while it is **unset** (the
    /// constructor leaves it unset) fails with code 2, as for `quantity`.
    pub fn distance(&self) -> Result<ValueInput, FeatureError> {
        match &self.distance {
            Some(distance) => Ok(distance.clone()),
            None => Err(FeatureError::InternalValidation(
                "the path pattern distance is unset",
            )),
        }
    }

    /// `distance` (set, §4.4): evaluated at once — a real in cm, an expression
    /// in the document's default length unit. A negative distance, or an
    /// expression that fails, fails with code 3 and keeps the previous value.
    pub fn set_distance(
        &mut self,
        comp: &Component,
        distance: ValueInput,
    ) -> Result<(), FeatureError> {
        if evaluate_distance(comp, &distance)? < 0.0 {
            return Err(FeatureError::InvalidArgument("distance"));
        }
        self.distance = Some(distance);
        Ok(())
    }

    /// `patternDistanceType` (get, §4.4): default from createInput (the
    /// constructor initialises Extent).
    #[must_use]
    pub const fn pattern_distance_type(&self) -> PatternDistanceType {
        self.pattern_distance_type
    }

    /// `patternDistanceType` (set, §4.4): delegates to the raw setter, so the
    /// range check runs (values above 1 fail with code 3).
    pub fn set_pattern_distance_type(
        &mut self,
        distance_type: PatternDistanceType,
    ) -> Result<(), FeatureError> {
        self.set_pattern_distance_type_raw(distance_type.api_value())
    }

    /// `patternDistanceType` (set) from the raw API integer: only 0 and 1
    /// exist; any other value fails with code 3 (the setter
    /// precedent settled for the sibling rectangular family).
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

    /// `startPoint` (get, §4.4): the fraction of total arc length.
    #[must_use]
    pub const fn start_point(&self) -> f64 {
        self.start_point
    }

    /// `startPoint` (set, §4.4): accepts `0 <= value <= 1` and fails with code 3
    /// otherwise — **no clamping**.
    pub fn set_start_point(&mut self, value: f64) -> Result<(), FeatureError> {
        if !(0.0..=1.0).contains(&value) {
            return Err(FeatureError::InvalidArgument(
                "startPoint must be within [0, 1] (§4.4)",
            ));
        }
        self.start_point = value;
        Ok(())
    }

    /// `isFlipDirection` (get, §4.4): default false.
    #[must_use]
    pub const fn is_flip_direction(&self) -> bool {
        self.is_flip_direction
    }

    /// `isFlipDirection` (set, §4.4): default false.
    pub const fn set_is_flip_direction(&mut self, flip: bool) {
        self.is_flip_direction = flip;
    }

    /// `isSymmetric` (get, §4.4): default false.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set, §4.4): default false.
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// `isOrientationAlongPath` (get, §4.4): default false — true means
    /// instances follow the path tangent.
    #[must_use]
    pub const fn is_orientation_along_path(&self) -> bool {
        self.is_orientation_along_path
    }

    /// `isOrientationAlongPath` (set, §4.4): default false. `createInput` does
    /// not set it; the constructor zeroes the byte the getter reads.
    pub const fn set_is_orientation_along_path(&mut self, along_path: bool) {
        self.is_orientation_along_path = along_path;
    }

    /// `patternComputeOption` (get, §4.4): default AdjustPatternCompute.
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// `patternComputeOption` (set, §4.4): delegates to the raw setter, so the
    /// range check runs (values above 2 fail with code 3).
    pub fn set_pattern_compute_option(
        &mut self,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        self.set_pattern_compute_option_raw(option.api_value())
    }

    /// `patternComputeOption` (set) from the raw API integer: the shared range
    /// check fails every value above 2 with code 3 (the circular-pattern
    /// precedent for the same enum).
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
// Stored path pattern state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric path pattern feature (§4.4). Direct
/// features have no state (§6.3 state pattern): their state readbacks return
/// null.
#[derive(Clone, Debug)]
pub struct PathPatternState {
    input_entities: Vec<PathPatternEntity>,
    path: Path,
    /// The settled element count (the input value; §22.1: quantity includes the
    /// seed).
    quantity: i64,
    /// The settled distance (cm).
    distance: f64,
    pattern_distance_type: PatternDistanceType,
    start_point: f64,
    is_flip_direction: bool,
    is_symmetric: bool,
    is_orientation_along_path: bool,
    pattern_compute_option: PatternComputeOptions,
    suppressed_element_ids: Vec<u64>,
    /// The `patternEntityType` the entities report (§4.4).
    pattern_entity_type: PatternEntityTypes,
    /// The §24.6 role parameters (`countU`, the provisional `Distance`), in
    /// allocation order.
    param_ids: Vec<crate::parameter::ParamId>,
}

/// A lazy placement rule shared by the element view and the body compute.
#[derive(Clone, Debug)]
pub(crate) struct PathPlacement {
    path: crate::path_eval::PathEval,
    start: f64,
    seed: cw_math::Point3,
    origin: (cw_math::Point3, cw_math::Vector3),
    pivot: Option<cw_math::Point3>,
    step: f64,
    symmetric: bool,
}
impl PathPlacement {
    fn new(comp: &Component, state: &PathPatternState) -> Option<Self> {
        let path = crate::path_eval::PathEval::new(comp, &state.path)?;
        let start = state.start_point * path.total;
        let seed = path.at(start)?.0;
        let origin = path.at(0.0)?;
        // Distance is a station measured from the selected end of the path.
        let mut step = if state.is_flip_direction {
            path.total - state.distance
        } else {
            state.distance
        } - start;
        if state.pattern_distance_type == PatternDistanceType::ExtentPatternDistanceType {
            let intervals = if state.is_symmetric {
                state.quantity / 2
            } else {
                state.quantity - 1
            };
            step /= intervals.max(1) as f64;
        }
        let pivot = state.is_orientation_along_path.then(|| {
            state
                .input_entities
                .iter()
                .find_map(|entity| match entity {
                    PathPatternEntity::BRepBody(id) => {
                        comp.body_geometry(*id).map(|b| b.bounding_box().center())
                    }
                    _ => None,
                })
                .unwrap_or(seed)
        });
        Some(Self {
            path,
            start,
            seed,
            origin,
            pivot,
            step,
            symmetric: state.is_symmetric,
        })
    }

    pub(crate) fn placement(&self, id: u64) -> Option<cw_math::Matrix4> {
        use cw_math::Matrix4;
        let index = if !self.symmetric {
            id as f64
        } else if id.is_multiple_of(2) {
            (id / 2) as f64
        } else {
            -(id.div_ceil(2) as f64)
        };
        let (point, tangent) = self.path.at(self.start + index * self.step)?;
        let delta = point - self.seed;
        let Some(pivot) = self.pivot else {
            return Some(Matrix4::from_translation(delta));
        };
        // The seed keeps the frame at the beginning of the path even
        // when the start station moves. Arcs follow the radius vector,
        // including stations on the tangent extensions.
        let mut m = if let [segment] = self.path.segments.as_slice()
            && let cw_geom::Curve3D::Arc(arc) = &segment.curve
        {
            let a = self.origin.0 - arc.center();
            let b = point - arc.center();
            let n = arc.normal();
            Matrix4::rotation(
                a.cross(b).dot(n).atan2(a.dot(b)),
                n,
                cw_math::Point3::ORIGIN,
            )
        } else {
            Matrix4::rotate_to(self.origin.1, tangent, None).ok()?
        };
        m.set_translation(delta + (pivot - m.transform_point(pivot)));
        Some(m)
    }
}

impl PathPatternState {
    /// The state from an input and the settled request values.
    pub(crate) fn new(input: &PathPatternFeatureInput, quantity: i64, distance: f64) -> Self {
        let pattern_entity_type = input
            .input_entities
            .first()
            .map_or(PatternEntityTypes::FacesPatternType, |e| e.entity_type());
        Self {
            input_entities: input.input_entities.clone(),
            path: input.path.clone(),
            quantity,
            distance,
            pattern_distance_type: input.pattern_distance_type,
            start_point: input.start_point,
            is_flip_direction: input.is_flip_direction,
            is_symmetric: input.is_symmetric,
            is_orientation_along_path: input.is_orientation_along_path,
            pattern_compute_option: input.pattern_compute_option,
            suppressed_element_ids: Vec::new(),
            pattern_entity_type,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The entities, all one kind or exactly one construction entity (§4.1).
    #[must_use]
    pub fn input_entities(&self) -> &[PathPatternEntity] {
        &self.input_entities
    }

    /// Sets the entities (§4.1, [RB on set]).
    pub fn set_input_entities(&mut self, entities: Vec<PathPatternEntity>) {
        self.input_entities = entities;
    }

    /// The path (§4.4).
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Sets the path (§4.4, [RB on set]).
    pub fn set_path(&mut self, path: Path) {
        self.path = path;
    }

    /// The settled element count (§4.4 `quantity`: includes the seed).
    #[must_use]
    pub const fn quantity(&self) -> i64 {
        self.quantity
    }

    /// The settled distance (§4.4 `distance`), in cm.
    #[must_use]
    pub const fn distance(&self) -> f64 {
        self.distance
    }

    /// The distance type (§4.4 `patternDistanceType`).
    #[must_use]
    pub const fn pattern_distance_type(&self) -> PatternDistanceType {
        self.pattern_distance_type
    }

    /// Sets the distance type (§4.4, [RB on set]).
    pub fn set_pattern_distance_type(&mut self, distance_type: PatternDistanceType) {
        self.pattern_distance_type = distance_type;
    }

    /// The start fraction (§4.4 `startPoint`).
    #[must_use]
    pub const fn start_point(&self) -> f64 {
        self.start_point
    }

    /// Sets the start fraction (§4.4, [RB on set]).
    pub fn set_start_point(&mut self, value: f64) {
        self.start_point = value;
    }

    /// The flip flag (§4.4 `isFlipDirection`).
    #[must_use]
    pub const fn is_flip_direction(&self) -> bool {
        self.is_flip_direction
    }

    /// Sets the flip flag (§4.4, [RB on set]).
    pub fn set_is_flip_direction(&mut self, flip: bool) {
        self.is_flip_direction = flip;
    }

    /// The symmetry flag (§4.4 `isSymmetric`).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// Sets the symmetry flag (§4.4, [RB on set]).
    pub fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// The orientation flag (§4.4 `isOrientationAlongPath`).
    #[must_use]
    pub const fn is_orientation_along_path(&self) -> bool {
        self.is_orientation_along_path
    }

    /// Sets the orientation flag (§4.4, [RB on set]).
    pub fn set_is_orientation_along_path(&mut self, along_path: bool) {
        self.is_orientation_along_path = along_path;
    }

    /// The pattern compute option (§4.4).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// Sets the pattern compute option (§4.4, [RB on set]).
    pub fn set_pattern_compute_option(&mut self, option: PatternComputeOptions) {
        self.pattern_compute_option = option;
    }

    /// The suppressed element ids (§4.4 `suppressedElementsIds`).
    #[must_use]
    pub fn suppressed_element_ids(&self) -> &[u64] {
        &self.suppressed_element_ids
    }

    /// Sets the suppressed element ids (§4.4, [RB on set]).
    pub fn set_suppressed_element_ids(&mut self, ids: Vec<u64>) {
        self.suppressed_element_ids = ids;
    }

    /// The `patternEntityType` the entities report (§4.4).
    #[must_use]
    pub const fn pattern_entity_type(&self) -> PatternEntityTypes {
        self.pattern_entity_type
    }

    /// The role parameters, in allocation order.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }
}

// ---------------------------------------------------------------------------
// Entity-kind validation (§4.1)
// ---------------------------------------------------------------------------

/// The §4.1 same-kind rule: all entities one kind, or exactly one construction
/// entity. Runs in `createInput` and in the `inputEntities` feature setter (the
/// §9.1 circular-pattern precedent).
fn validate_path_pattern_entity_kinds(entities: &[PathPatternEntity]) -> Result<(), FeatureError> {
    // An empty collection passes here; `add` rejects it with code 2.
    let Some(&first_entity) = entities.first() else {
        return Ok(());
    };
    let first = first_entity.kind();
    if entities.iter().all(|e| e.kind() == first) {
        if first == "construction" && entities.len() > 1 {
            // Exactly one construction entity (§4.1).
            return Err(FeatureError::InvalidArgument(
                "exactly one construction entity is accepted (§4.1)",
            ));
        }
        return Ok(());
    }
    Err(FeatureError::InvalidArgument(
        "the input entities must all be one kind (§4.1)",
    ))
}

// ---------------------------------------------------------------------------
// The collection (§4.4)
// ---------------------------------------------------------------------------

/// The `PathPatternFeatures` collection view (§4.4): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct PathPatternFeatures<'a> {
    comp: &'a Component,
}

impl<'a> PathPatternFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The path pattern features in creation order (§4.4).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::PathPattern)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§4.4): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<PathPatternFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(PathPatternFeature::new(self.comp, id))
    }

    /// `count` (§4.4): the live path pattern features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§4.4): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<PathPatternFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(PathPatternFeature::new(self.comp, id))
    }

    /// §4.4 `createInput(inputEntities, path, quantity, distance,
    /// patternDistanceType)`: the members are stored through the input
    /// setters in that order, so the same-kind rule and the quantity and
    /// distance evaluation run here.
    pub fn create_input(
        comp: &Component,
        input_entities: Vec<PathPatternEntity>,
        path: Path,
        quantity: ValueInput,
        distance: ValueInput,
        pattern_distance_type: PatternDistanceType,
    ) -> Result<PathPatternFeatureInput, FeatureError> {
        Self::create_input_raw(
            comp,
            Some(input_entities),
            Some(path),
            Some(quantity),
            Some(distance),
            pattern_distance_type.api_value(),
        )
    }

    /// §4.4 `createInput` from the raw API: a null member fails
    /// with code 3 in argument order — `inputEntities`, `path`, `quantity`,
    /// `distance` — then the `patternDistanceType` range check (only 0/1
    /// exist), then the setters in order: entities (the same-kind rule), path,
    /// quantity, distance (code 3 for a failed evaluation, a count below 1 or
    /// a negative distance).
    pub fn create_input_raw(
        comp: &Component,
        input_entities: Option<Vec<PathPatternEntity>>,
        path: Option<Path>,
        quantity: Option<ValueInput>,
        distance: Option<ValueInput>,
        pattern_distance_type: i32,
    ) -> Result<PathPatternFeatureInput, FeatureError> {
        // The null checks run in argument order.
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let Some(path) = path else {
            return Err(FeatureError::NullArgument("path"));
        };
        let Some(quantity) = quantity else {
            return Err(FeatureError::NullArgument("quantity"));
        };
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        let mut input = PathPatternFeatureInput::new();
        input.set_input_entities(Some(input_entities))?;
        input.set_path(Some(path))?;
        input.set_quantity(comp, quantity)?;
        input.set_distance(comp, distance)?;
        // The distance type setter runs last and takes only the two values.
        if !PatternDistanceType::in_range(pattern_distance_type) {
            return Err(FeatureError::EnumOutOfRange("patternDistanceType"));
        }
        input.pattern_distance_type = match pattern_distance_type {
            0 => PatternDistanceType::ExtentPatternDistanceType,
            _ => PatternDistanceType::SpacingPatternDistanceType,
        };
        Ok(input)
    }

    /// §4.4 `add(input)`: creates the path pattern. See [`add_path_pattern`].
    pub fn add(
        comp: &mut Component,
        input: &mut PathPatternFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_path_pattern(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§4.4)
// ---------------------------------------------------------------------------

/// §4.4 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a target base feature that is not one in edit, the endpoint
/// rule, a same-kind violation or a quantity or distance that no longer
/// evaluates; code 2 for an empty entity list, an unset quantity or distance,
/// a count below 2 or an empty path.
pub fn add_path_pattern(
    comp: &mut Component,
    input: &PathPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_path_pattern(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The path-pattern role parameters, in order: the shared pattern-base count
/// `countU`, then the spacing length `PathPatternDelta`.
const PATH_PATTERN_ROLES: &[&str] = &["countU", "PathPatternDelta"];

/// A path-pattern quantity: a real as given, an expression as a unitless
/// value that may name parameters, rounded half away from zero into the 32-bit
/// range. A failed or dimensioned expression fails with code 3.
pub(crate) fn evaluate_quantity(
    comp: &Component,
    quantity: &ValueInput,
) -> Result<i64, FeatureError> {
    let value = match quantity {
        ValueInput::Real(v) => *v,
        ValueInput::Expression(text) => {
            let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
            comp.params()
                .evaluate(text, "", &context)
                .map_err(|_| FeatureError::InvalidArgument("quantity"))?
        }
    };
    if value.is_nan() {
        return Err(FeatureError::InvalidArgument("quantity"));
    }
    Ok(value
        .round()
        .clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i64)
}

/// A path-pattern distance in cm: a real as given, an expression in the
/// document's default length unit. A failed expression fails with code 3.
pub(crate) fn evaluate_distance(
    comp: &Component,
    distance: &ValueInput,
) -> Result<f64, FeatureError> {
    match distance {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp
            .params()
            .evaluate(text, "cm", comp.document_units())
            .map_err(|_| FeatureError::InvalidArgument("distance")),
    }
}

/// §3.5: a body or occurrence an active Remove has removed is absent in the
/// current timeline state, so it cannot be patterned (code 3).
fn check_removed_entities(
    comp: &Component,
    entities: &[PathPatternEntity],
) -> Result<(), FeatureError> {
    comp.check_body_inputs(entities.iter().filter_map(|entity| match entity {
        PathPatternEntity::BRepBody(body) => Some(body),
        _ => None,
    }))?;
    comp.check_occurrence_inputs(entities.iter().filter_map(|entity| match entity {
        PathPatternEntity::Occurrence(occurrence) => Some(occurrence),
        _ => None,
    }))
}

fn plan_path(
    comp: &Component,
    inputs: &crate::body_ops::InputSnapshot,
    state: &PathPatternState,
    name: &str,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    use crate::copy_ops::{CopyInput, Placement, plan_copies};
    if state.quantity < 2 || state.distance < 0.0 {
        return Err(FeatureError::InvalidArgument("path pattern parameters"));
    }
    let Some(path) = PathPlacement::new(comp, state) else {
        return Ok(None);
    };
    let entities: Vec<_> = state
        .input_entities
        .iter()
        .filter_map(|e| match e {
            PathPatternEntity::BRepBody(id) => Some(CopyInput::Body(*id)),
            PathPatternEntity::BRepFace(id) => Some(CopyInput::Face(*id)),
            PathPatternEntity::Feature(id) => Some(CopyInput::Feature(*id)),
            _ => None,
        })
        .collect();
    // Resolve the sources before walking a possibly very large element span.
    let placements = (1..state.quantity as u64)
        .filter(|id| !state.suppressed_element_ids.contains(id))
        .map(|id| {
            path.placement(id)
                .map(Placement::Rigid)
                .ok_or(FeatureError::InternalValidation(
                    "path pattern placement failed",
                ))
        });
    plan_copies(comp, inputs, &entities, placements, name)
}

fn recompute(comp: &mut Component, id: FeatureId) {
    crate::body_ops::recompute_with(comp, id, |comp, inputs| {
        let Some(state) = comp.path_pattern_state(id) else {
            return Ok(None);
        };
        plan_path(
            comp,
            inputs,
            state,
            comp.feature(id).map_or("", Feature::name),
        )
    });
}

pub(crate) fn refresh_parameters(comp: &mut Component, id: FeatureId) {
    let Some(state) = comp.path_pattern_state(id) else {
        return;
    };
    let read = |index| {
        state
            .param_ids
            .get(index)
            .and_then(|p| comp.params().value(*p, comp.document_units()).ok())
    };
    let (Some(count), Some(distance)) = (read(0), read(1)) else {
        return;
    };
    if let Some(state) = comp.path_pattern_state_mut(id) {
        state.quantity = i64::from(count.round() as i32);
        state.distance = distance;
    }
    recompute(comp, id);
}

fn create_path_pattern(
    comp: &mut Component,
    input: &PathPatternFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }

    // The endpoint rule (creation helper): a pattern that would run off the
    // path end fails with code 3; every other combination in [0, 1] is passed
    // on.
    if (input.start_point == 0.0 && input.is_flip_direction)
        || (input.start_point == 1.0 && !input.is_flip_direction)
    {
        return Err(FeatureError::InvalidArgument(
            "the pattern would run off the path end",
        ));
    }

    // The entities: an empty list has no pattern type (code 2); mixed kinds or
    // more than one construction entity fail with code 3.
    if input.input_entities.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the pattern has no entities to determine its type from",
        ));
    }
    validate_path_pattern_entity_kinds(&input.input_entities)?;
    // §3.5: a removed body or occurrence is absent (code 3).
    check_removed_entities(comp, &input.input_entities)?;

    // The quantity and distance must be set (code 2) and are evaluated again.
    let (Some(quantity_input), Some(distance_input)) = (&input.quantity, &input.distance) else {
        return Err(FeatureError::InternalValidation(
            "the path pattern quantity or distance is unset",
        ));
    };
    let quantity = evaluate_quantity(comp, quantity_input)?;
    let distance = evaluate_distance(comp, distance_input)?;
    if distance < 0.0 {
        return Err(FeatureError::InvalidArgument("distance"));
    }
    if quantity < 2 {
        return Err(FeatureError::InternalValidation(
            "a path pattern needs at least two elements",
        ));
    }
    // The path chain must hold a curve (code 2). It is used as given: the
    // connection of its curves is not checked.
    if input.path.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the path pattern path has no curves",
        ));
    }

    let mut state = PathPatternState::new(input, quantity, distance);
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let name = comp.next_feature_name(FeatureClass::PathPattern);
    let planned = plan_path(comp, &inputs, &state, &name)?;

    // A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::PathPattern, PATH_PATTERN_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::PathPattern, PATH_PATTERN_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state pattern):
    // a direct feature has no timeline object, so its state readbacks return
    // null. `countU` keeps the quantity's expression text and holds the
    // rounded count; the delta parameter holds only the evaluated length.
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh path pattern feature is not live",
                ));
            }
        };
        if let Some(count_id) = param_ids.first().copied() {
            comp.write_value(count_id, quantity_input);
            let text = match quantity_input {
                ValueInput::Expression(text) => text.clone(),
                ValueInput::Real(_) => comp
                    .param(count_id)
                    .map(|p| p.expression().to_owned())
                    .unwrap_or_default(),
            };
            if let Some(param) = comp.param_mut(count_id) {
                param.set_real(&text, quantity as f64);
            }
        }
        if let Some(delta_id) = param_ids.get(1).copied() {
            comp.write_value(delta_id, &ValueInput::Real(distance));
        }

        state.set_param_ids(param_ids);
        comp.set_path_pattern_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }

    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§4.4)
// ---------------------------------------------------------------------------

/// The `PathPatternFeature` readback surface (§4.4).
#[derive(Clone, Copy, Debug)]
pub struct PathPatternFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> PathPatternFeature<'a> {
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

    fn state(&self) -> Option<&'a PathPatternState> {
        self.comp.path_pattern_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// lookup is state-gated: §4.4 settles `quantity`/`distance` as null when
    /// non-parametric.
    fn param_with_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        self.state().and_then(|s| {
            s.param_ids
                .iter()
                .find(|pid| self.comp.param(**pid).is_some_and(|p| p.role() == role))
                .and_then(|pid| self.comp.param(*pid))
        })
    }

    /// `inputEntities` (get, §4.1/§4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [PathPatternEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `path` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn path(&self) -> Option<&'a Path> {
        self.state().map(PathPatternState::path)
    }

    /// `quantity -> ModelParameter` (§4.4): **null when non-parametric**. The
    /// count includes the seed (§22.1) and counts suppressed elements too.
    #[must_use]
    pub fn quantity_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("countU")
    }

    /// `distance -> ModelParameter` (§4.4): the `PathPatternDelta` length;
    /// **null when non-parametric**.
    #[must_use]
    pub fn distance_param(&self) -> Option<&'a ModelParameter> {
        self.param_with_role("PathPatternDelta")
    }

    /// `patternDistanceType` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn pattern_distance_type(&self) -> Option<PatternDistanceType> {
        self.state().map(PathPatternState::pattern_distance_type)
    }

    /// `startPoint` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn start_point(&self) -> Option<f64> {
        self.state().map(PathPatternState::start_point)
    }

    /// `isFlipDirection` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_flip_direction(&self) -> Option<bool> {
        self.state().map(PathPatternState::is_flip_direction)
    }

    /// `isSymmetric` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(PathPatternState::is_symmetric)
    }

    /// `isOrientationAlongPath` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_orientation_along_path(&self) -> Option<bool> {
        self.state()
            .map(PathPatternState::is_orientation_along_path)
    }

    /// `suppressedElementsIds` (get [RB on set], §4.4): the ids of the
    /// suppressed pattern elements.
    #[must_use]
    pub fn suppressed_element_ids(&self) -> Option<&'a [u64]> {
        self.state().map(|s| s.suppressed_element_ids.as_slice())
    }

    /// `patternElements -> PatternElements` (§4.4, §4.6): the settled element
    /// list — zero-based ids, the first element identity, the suppression flag
    /// from `suppressedElementsIds`. The count includes the seed (§22.1). The
    /// view is lazy (finding 5): a saturated huge quantity enumerates without
    /// allocating.
    #[must_use]
    pub fn pattern_elements(&self) -> Option<PatternElements> {
        let state = self.state()?;
        let elements = PatternElements::span(
            self.feature,
            state.quantity.max(0) as u64,
            state.suppressed_element_ids.clone(),
        );
        Some(if let Some(path) = PathPlacement::new(self.comp, state) {
            elements.with_path(path)
        } else {
            elements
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

    /// `patternEntityType -> PatternEntityTypes` (§4.4).
    #[must_use]
    pub fn pattern_entity_type(&self) -> Option<PatternEntityTypes> {
        self.state().map(PathPatternState::pattern_entity_type)
    }

    /// `patternComputeOption` (get, §4.4): null for a direct feature (§6.3).
    #[must_use]
    pub fn pattern_compute_option(&self) -> Option<PatternComputeOptions> {
        self.state().map(PathPatternState::pattern_compute_option)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§4.4, all setters need rollTo): associated functions
    // over the component, the house pattern for feature-side setters (chamfer
    // §8.4 precedent).
    // -----------------------------------------------------------------------

    /// `inputEntities` (set [RB], §4.1/§4.4): the roll-back gate first (code 3
    /// when not editable), then the same validation as `createInput`.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<PathPatternEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        validate_path_pattern_entity_kinds(&entities)?;
        check_removed_entities(comp, &entities)?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_input_entities(entities);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `path` (set [RB on set], §4.4): the roll-back gate first.
    pub fn set_path(
        comp: &mut Component,
        feature: FeatureId,
        path: Path,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_path(path);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `startPoint` (set [RB on set], §4.4): the value check runs first —
    /// outside [0, 1] fails with code 3, no clamping — then the
    /// roll-back gate.
    pub fn set_start_point(
        comp: &mut Component,
        feature: FeatureId,
        value: f64,
    ) -> Result<(), FeatureError> {
        if !(0.0..=1.0).contains(&value) {
            return Err(FeatureError::InvalidArgument(
                "startPoint must be within [0, 1] (§4.4)",
            ));
        }
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_start_point(value);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `isFlipDirection` (set [RB on set], §4.4): the roll-back gate first.
    pub fn set_is_flip_direction(
        comp: &mut Component,
        feature: FeatureId,
        flip: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_is_flip_direction(flip);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `patternDistanceType` (set [RB on set], §4.4): delegates to the raw
    /// setter, so the range check runs (values above 1 fail with code 3).
    pub fn set_pattern_distance_type(
        comp: &mut Component,
        feature: FeatureId,
        distance_type: PatternDistanceType,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_distance_type_raw(comp, feature, distance_type.api_value())
    }

    /// `patternDistanceType` (set [RB on set], §4.4) from the raw API integer:
    /// the value check runs first (only 0/1 exist), then the roll-back gate.
    pub fn set_pattern_distance_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !PatternDistanceType::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternDistanceType"));
        }
        comp.rollback_state(feature).check()?;
        let distance_type = match value {
            0 => PatternDistanceType::ExtentPatternDistanceType,
            _ => PatternDistanceType::SpacingPatternDistanceType,
        };
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_pattern_distance_type(distance_type);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `isSymmetric` (set [RB on set], §4.4): the roll-back gate first.
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_is_symmetric(symmetric);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `isOrientationAlongPath` (set [RB on set], §4.4): the roll-back gate
    /// first.
    pub fn set_is_orientation_along_path(
        comp: &mut Component,
        feature: FeatureId,
        along_path: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_is_orientation_along_path(along_path);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `suppressedElementsIds` (set [RB on set], §4.4): the roll-back gate
    /// first.
    pub fn set_suppressed_element_ids(
        comp: &mut Component,
        feature: FeatureId,
        ids: Vec<u64>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_suppressed_element_ids(ids);
        }
        recompute(comp, feature);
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
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            if suppressed {
                if !s.suppressed_element_ids.contains(&element_id) {
                    s.suppressed_element_ids.push(element_id);
                }
            } else {
                s.suppressed_element_ids.retain(|id| *id != element_id);
            }
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `patternComputeOption` (set [RB on set], §4.4): delegates to the raw
    /// setter, so the range check runs (values above 2 fail with code 3).
    pub fn set_pattern_compute_option(
        comp: &mut Component,
        feature: FeatureId,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_compute_option_raw(comp, feature, option.api_value())
    }

    /// `patternComputeOption` (set [RB on set], §4.4) from the raw API integer:
    /// the value check runs first (code 3 above 2, the circular-pattern
    /// precedent for the same enum), then the roll-back gate.
    pub fn set_pattern_compute_option_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !PatternComputeOptions::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("patternComputeOption"));
        }
        comp.rollback_state(feature).check()?;
        let option = match value {
            0 => PatternComputeOptions::OptimizedPatternCompute,
            1 => PatternComputeOptions::IdenticalPatternCompute,
            _ => PatternComputeOptions::AdjustPatternCompute,
        };
        if let Some(s) = comp.path_pattern_state_mut(feature) {
            s.set_pattern_compute_option(option);
        }
        recompute(comp, feature);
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
    use crate::loft::PathEntity;
    use crate::{Component, add_path_pattern};
    use cw_topology::EdgeId;

    fn entities() -> Vec<PathPatternEntity> {
        vec![
            PathPatternEntity::BRepFace(FaceId::new(0)),
            PathPatternEntity::BRepFace(FaceId::new(1)),
        ]
    }

    fn path() -> Path {
        Path::from_entities(vec![
            PathEntity::BRepEdge(EdgeId::new(0)),
            PathEntity::BRepEdge(EdgeId::new(1)),
        ])
    }

    fn quantity() -> ValueInput {
        ValueInput::Real(3.0)
    }

    fn distance() -> ValueInput {
        ValueInput::Real(2.0)
    }

    fn full_input() -> PathPatternFeatureInput {
        PathPatternFeatures::create_input(
            &Component::new(),
            entities(),
            path(),
            quantity(),
            distance(),
            PatternDistanceType::ExtentPatternDistanceType,
        )
        .unwrap()
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §4.4 defaults: startPoint 0.0, flip/symmetry/orientation false,
        // patternComputeOption AdjustPatternCompute, no target base feature.
        let input = PathPatternFeatureInput::new();
        assert_eq!(input.start_point(), DEFAULT_START_POINT);
        assert!(!input.is_flip_direction());
        assert!(!input.is_symmetric());
        assert!(!input.is_orientation_along_path());
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::AdjustPatternCompute
        );
        assert!(input.target_base_feature().is_none());
        assert!(input.path().is_empty());
        // §4.4 lists no default for quantity/distance: the constructor leaves
        // them unset and reading them fails with code 2.
        assert!(input.quantity().is_err());
        assert!(input.distance().is_err());
        assert_eq!(
            input.quantity().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );

        // §4.4 null order (argument order): entities, path, quantity, distance
        // (code 3 each).
        let err =
            PathPatternFeatures::create_input_raw(&Component::new(), None, None, None, None, 0)
                .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(entities()),
            None,
            None,
            None,
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("path")));
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(entities()),
            Some(path()),
            None,
            None,
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("quantity")));
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(entities()),
            Some(path()),
            Some(quantity()),
            None,
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
    }

    #[test]
    fn create_input_stores_members_and_validates_kinds() {
        let input = PathPatternFeatures::create_input(
            &Component::new(),
            entities(),
            path(),
            quantity(),
            distance(),
            PatternDistanceType::SpacingPatternDistanceType,
        )
        .unwrap();
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.path(), &path());
        assert_eq!(input.quantity().unwrap(), ValueInput::Real(3.0));
        assert_eq!(input.distance().unwrap(), ValueInput::Real(2.0));
        assert_eq!(
            input.pattern_distance_type(),
            PatternDistanceType::SpacingPatternDistanceType
        );
        // The distance type check: only 0/1 exist (the rectangular precedent).
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(entities()),
            Some(path()),
            Some(quantity()),
            Some(distance()),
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
            PathPatternEntity::BRepFace(FaceId::new(0)),
            PathPatternEntity::BRepBody(BodyId::new(0)),
        ];
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(mixed),
            Some(path()),
            Some(quantity()),
            Some(distance()),
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // Two construction entities fail (§4.1: exactly one).
        let two_construction = vec![
            PathPatternEntity::ConstructionPlane(PlaneId(0)),
            PathPatternEntity::ConstructionAxis(ConstructionAxisId(
                crate::component::ComponentId::NULL,
                0,
            )),
        ];
        let err = PathPatternFeatures::create_input_raw(
            &Component::new(),
            Some(two_construction),
            Some(path()),
            Some(quantity()),
            Some(distance()),
            0,
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
    }

    #[test]
    fn input_setters_reject_null_and_out_of_range() {
        let mut input = PathPatternFeatureInput::new();
        // §24.7 general rule: null entities/path fail with code 3; startPoint
        // outside [0, 1] fails with code 3 (no clamping); patternDistanceType
        // above 1 and patternComputeOption above 2 fail with code 3.
        let err = input.set_input_entities(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = input.set_path(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("path")));
        let err = input.set_start_point(1.5).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        let err = input.set_start_point(-0.5).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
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
        input.set_path(Some(path())).unwrap();
        input.set_start_point(0.25).unwrap();
        input
            .set_pattern_distance_type(PatternDistanceType::SpacingPatternDistanceType)
            .unwrap();
        input
            .set_pattern_compute_option(PatternComputeOptions::OptimizedPatternCompute)
            .unwrap();
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.path(), &path());
        assert_eq!(input.start_point(), 0.25);
        assert_eq!(
            input.pattern_distance_type(),
            PatternDistanceType::SpacingPatternDistanceType
        );
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::OptimizedPatternCompute
        );
    }

    #[test]
    fn add_creates_feature_with_role_params() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The role parameters are allocated in the fixed source order: the
        // confirmed shared `countU` first, then the provisional `Distance`.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 2);
        assert_eq!(f.class(), FeatureClass::PathPattern);
        let roles: Vec<&str> = f
            .parameters()
            .iter()
            .filter_map(|pid| comp.param(*pid))
            .map(|p| p.role())
            .collect();
        assert_eq!(roles, vec!["countU", "PathPatternDelta"]);
        // The state readbacks.
        assert_eq!(feature.input_entities().unwrap().len(), 2);
        assert_eq!(feature.path(), Some(&path()));
        assert_eq!(
            feature.pattern_distance_type(),
            Some(PatternDistanceType::ExtentPatternDistanceType)
        );
        assert_eq!(feature.start_point(), Some(0.0));
        assert_eq!(feature.is_flip_direction(), Some(false));
        assert_eq!(feature.is_symmetric(), Some(false));
        assert_eq!(feature.is_orientation_along_path(), Some(false));
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::AdjustPatternCompute)
        );
        assert_eq!(
            feature.pattern_entity_type(),
            Some(PatternEntityTypes::FacesPatternType)
        );
        // The quantity parameter counts the seed (§22.1): three elements.
        assert!(
            feature
                .quantity_param()
                .is_some_and(|p| p.role() == "countU")
        );
        assert!(
            feature
                .distance_param()
                .is_some_and(|p| p.role() == "PathPatternDelta")
        );
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(elements.count(), 3);
        assert!(!elements.item(0).unwrap().is_suppressed());
    }

    #[test]
    fn a_saturated_quantity_stays_readable() {
        // A huge quantity rounds into the 32-bit range; the lazy element view
        // keeps the large count readable without allocating.

        let mut comp = Component::new();
        let mut input = full_input();
        input
            .set_quantity(&Component::new(), ValueInput::Real(1e300))
            .unwrap();
        let id = add_path_pattern(&mut comp, &input).unwrap();
        assert_eq!(
            comp.path_pattern_state(id).unwrap().quantity,
            i64::from(i32::MAX)
        );
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(elements.count(), i32::MAX as usize);
        assert_eq!(elements.item(4).unwrap().id(), 4);
        assert!(elements.item(elements.count()).is_none());
    }

    #[test]
    fn add_endpoint_rule() {
        // §4.4 (round 3, creation helper): startPoint exactly 0 with
        // flip, or exactly 1 without flip, fails with code 3.
        for (start, flip, fails) in [
            (0.0, false, false),
            (0.0, true, true),
            (1.0, false, true),
            (1.0, true, false),
            (0.5, false, false),
            (0.5, true, false),
        ] {
            let mut comp = Component::new();
            let mut input = full_input();
            input.set_start_point(start).unwrap();
            input.set_is_flip_direction(flip);
            let result = add_path_pattern(&mut comp, &input);
            if fails {
                let err = result.unwrap_err();
                assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
                assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
            } else {
                assert!(result.is_ok(), "start {start} flip {flip} should pass");
                assert_eq!(PathPatternFeatures::new(&comp).count(), 1);
            }
        }
    }

    #[test]
    fn add_with_mixed_kinds_fails() {
        let mut comp = Component::new();
        // An input whose entity kinds were mixed after createInput fails at add.
        let mut input = full_input();
        input
            .input_entities
            .push(PathPatternEntity::BRepBody(BodyId::new(0)));
        let err = add_path_pattern(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_with_unset_quantity_or_distance_fails() {
        // A still-unset quantity or distance fails at add with code 2.
        let mut comp = Component::new();
        let mut input = full_input();
        input.quantity = None;
        let err = add_path_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        let mut input = full_input();
        input.distance = None;
        let err = add_path_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_evaluates_expression_quantity_and_distance() {
        let mut comp = Component::new();
        let mut input = full_input();
        input
            .set_quantity(&comp, ValueInput::Expression("3 + 1".to_owned()))
            .unwrap();
        input
            .set_distance(&comp, ValueInput::Expression("2 cm".to_owned()))
            .unwrap();
        let id = add_path_pattern(&mut comp, &input).unwrap();
        let state = comp.path_pattern_state(id).unwrap();
        assert_eq!(state.quantity(), 4);
        assert!((state.distance() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn direct_design_has_no_state_but_keeps_the_role_params() {
        let mut comp = Component::new_direct();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // §6.3: a direct feature has no state, so its state readbacks are null.
        assert!(feature.input_entities().is_none());
        assert!(feature.path().is_none());
        assert!(feature.pattern_distance_type().is_none());
        assert!(feature.start_point().is_none());
        assert!(feature.is_flip_direction().is_none());
        assert!(feature.is_symmetric().is_none());
        assert!(feature.is_orientation_along_path().is_none());
        assert!(feature.pattern_compute_option().is_none());
        assert!(feature.pattern_entity_type().is_none());
        assert!(feature.pattern_elements().is_none());
        // §4.4: quantity/distance are ModelParameters, null when
        // non-parametric — the state-gated readbacks read null here.
        assert!(feature.quantity_param().is_none());
        assert!(feature.distance_param().is_none());
        // The role parameters still exist on the feature (the shared add body
        // allocates them).
        assert_eq!(feature.feature().unwrap().parameters().len(), 2);
    }

    #[test]
    fn gated_setters_need_rollback() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        // The marker is at the end: the feature is not rolled back, so the gated
        // setters fail with code 3 (§1.6).
        let err = PathPatternFeature::set_is_symmetric(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PathPatternFeature::set_path(&mut comp, id, path()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PathPatternFeature::set_start_point(&mut comp, id, 0.5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        PathPatternFeature::set_is_symmetric(&mut comp, id, true).unwrap();
        PathPatternFeature::set_is_flip_direction(&mut comp, id, true).unwrap();
        PathPatternFeature::set_is_orientation_along_path(&mut comp, id, true).unwrap();
        PathPatternFeature::set_start_point(&mut comp, id, 0.5).unwrap();
        PathPatternFeature::set_path(&mut comp, id, Path::new()).unwrap();
        PathPatternFeature::set_suppressed_element_ids(&mut comp, id, vec![1]).unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.is_symmetric(), Some(true));
        assert_eq!(feature.is_flip_direction(), Some(true));
        assert_eq!(feature.is_orientation_along_path(), Some(true));
        assert_eq!(feature.start_point(), Some(0.5));
        assert_eq!(feature.path(), Some(&Path::new()));
        assert_eq!(feature.suppressed_element_ids(), Some(&[1u64][..]));
        // The suppression flag reaches the element list.
        let elements = feature.pattern_elements().unwrap();
        assert!(elements.item(1).unwrap().is_suppressed());
    }

    #[test]
    fn element_suppression_routes_through_the_feature() {
        // Finding 9: the routed element edit survives the pattern_elements
        // re-read (the owned copy's own setter lost it). The fixture quantity
        // is 3 (ids 0..2, §4.4: the count includes the seed).
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        comp.roll_to(id).unwrap();
        PathPatternFeature::set_element_suppressed(&mut comp, id, 2, true).unwrap();
        {
            let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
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
        PathPatternFeature::set_element_suppressed(&mut comp, id, 2, false).unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert!(
            !feature
                .pattern_elements()
                .unwrap()
                .by_id(2)
                .unwrap()
                .is_suppressed()
        );
        assert!(feature.suppressed_element_ids().unwrap().is_empty());
    }

    #[test]
    fn start_point_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        // The value check runs before the gate.
        let err = PathPatternFeature::set_start_point(&mut comp, id, 1.5).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // An in-range value with the marker at the end fails the gate.
        let err = PathPatternFeature::set_start_point(&mut comp, id, 0.5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        PathPatternFeature::set_start_point(&mut comp, id, 0.75).unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.start_point(), Some(0.75));
    }

    #[test]
    fn pattern_distance_type_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        // The value check runs before the gate.
        let err = PathPatternFeature::set_pattern_distance_type_raw(&mut comp, id, 2).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternDistanceType")
        ));
        // An in-range value with the marker at the end fails the gate.
        let err = PathPatternFeature::set_pattern_distance_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        PathPatternFeature::set_pattern_distance_type(
            &mut comp,
            id,
            PatternDistanceType::SpacingPatternDistanceType,
        )
        .unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.pattern_distance_type(),
            Some(PatternDistanceType::SpacingPatternDistanceType)
        );
    }

    #[test]
    fn pattern_compute_option_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        // The value check runs before the gate.
        let err = PathPatternFeature::set_pattern_compute_option_raw(&mut comp, id, 3).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternComputeOption")
        ));
        // An in-range value with the marker at the end fails the gate.
        let err = PathPatternFeature::set_pattern_compute_option_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        PathPatternFeature::set_pattern_compute_option(
            &mut comp,
            id,
            PatternComputeOptions::IdenticalPatternCompute,
        )
        .unwrap();
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::IdenticalPatternCompute)
        );
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        let view = PathPatternFeatures::new(&comp);
        assert_eq!(view.count(), 1);
        // The default name is the class name plus the running number.
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(view.item_by_name(&name).is_some());
        assert!(view.item_by_name("PathPattern9999").is_none());
        assert_eq!(view.item(0).unwrap().id(), id);
        // Index out of range fails with code 3 (§1.2).
        let err = view.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn result_features_is_null() {
        let mut comp = Component::new();
        add_path_pattern(&mut comp, &full_input()).unwrap();
        // §4.4: resultFeatures is null when parametric (the shared
        // implementation returns null for every parametric pattern).
        let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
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
                PathPatternEntity::BRepBody(BodyId::new(1)),
                PathPatternEntity::BRepBody(gone),
            ],
            vec![PathPatternEntity::Occurrence(occurrence)],
        ];
        let with = |list: &Vec<PathPatternEntity>| {
            let mut input = full_input();
            input.input_entities = list.clone();
            input
        };
        for list in &lists {
            let err = add_path_pattern(&mut comp, &with(list)).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        let id = add_path_pattern(&mut comp, &full_input()).unwrap();
        comp.roll_to(id).unwrap();
        for list in &lists {
            let err =
                PathPatternFeature::set_input_entities(&mut comp, id, list.clone()).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        comp.roll_to(first).unwrap();
        for list in &lists {
            assert!(add_path_pattern(&mut comp, &with(list)).is_ok());
        }
    }
}
