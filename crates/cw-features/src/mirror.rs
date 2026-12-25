//! The mirror feature family (M-Z §4.1): the `MirrorFeatures` collection, the
//! `MirrorFeatureInput` request builder and the `MirrorFeature` readback
//! surface, modelled on the settled §4.1 ground truth.
//!
//! Settled facts modelled here:
//! - §4.1 input-entity rules (shared by all pattern and mirror features): the
//!   collection holds BRepFace, PartFeature (any Feature), BRepBody or
//!   Occurrence objects and every entry must be the same type; or
//!   ConstructionPoint, ConstructionAxis or ConstructionPlane may be used
//!   instead, but then the collection must hold **exactly one** entry. The
//!   same-kind validation runs in `createInput` (the §9.1 circular-pattern
//!   precedent) and in the `inputEntities` feature setter.
//! - §4.1 `mirrorPlane` is a BRepFace or a ConstructionPlane. No planarity
//!   check runs anywhere: at `add` the mirror plane of a face goes through the
//!   face's centre with the surface normal at the middle of its parameter
//!   range (reversed for a reversed face). `mirrorPlane` is **parametric
//!   designs only**.
//! - §4.1 `MirrorFeatureInput` defaults: `patternComputeOption`
//!   **AdjustPatternCompute** (2, the shared pattern-input constructor),
//!   `isCombine` **false**, `stitchTolerance` `ValueInput.createByReal(0.01)`
//!   (0.01 cm, the input constructor); `targetBaseFeature` null. The
//!   `stitchTolerance` setter rejects a null ValueInput with code 3 and performs
//!   no range or unit check at set time.
//! - §4.1 `MirrorFeature`: `inputEntities`/`patternComputeOption`/`isCombine`
//!   are RW (setting needs rollTo); `mirrorPlane` is RW, parametric designs
//!   only, setting needs rollTo; `stitchTolerance` is a **ModelParameter**
//!   (read-only reference; edit its value — there is no feature-side setter).
//!   `patternElements` is a `PatternElements` (§4.6); `resultFeatures` is
//!   **null when parametric** (the shared pattern implementation
//!   returns null for every parametric pattern).
//! - §4.1 storage: a parametric mirror of faces, bodies or features owns one
//!   parameter, `mirrorStitchTolerance` (a length), holding the input's
//!   stitch tolerance (0.01 cm by default), whether or not `isCombine` is set.
//!   A mirror of construction geometry or of occurrences, and every mirror in
//!   a direct design, owns no parameter, and its `stitchTolerance` read fails
//!   with code 2. The base data is built with a pattern count of 2 (original
//!   + mirror), so `patternElements` enumerates two elements.
//! - `createInput` and the `inputEntities` setter accept an empty entity list;
//!   `add` fails on it with code 2 and creates nothing.
//! - §6.3 state pattern: the state readbacks return null for a direct feature.

use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::PatternComputeOptions;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::ConstructionPointId;
use crate::parameter::ModelParameter;
use crate::pattern_elements::{PatternElement, PatternElements};
use crate::sweep::ConstructionAxisId;

/// The default stitch tolerance the input constructor stores:
/// `ValueInput.createByReal(0.01)`, i.e. 0.01 cm = 0.1 mm (§4.1).
pub const DEFAULT_STITCH_TOLERANCE: f64 = 0.01;

/// One input entity of a mirror (§4.1): all entities must be one kind —
/// BRepFace, Feature, BRepBody or Occurrence — mixed kinds are rejected; or
/// exactly one construction entity (ConstructionPoint, ConstructionAxis or
/// ConstructionPlane).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MirrorEntity {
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

impl MirrorEntity {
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
}

/// The mirror plane (§4.1): a BRepFace or a ConstructionPlane. Any face is
/// accepted, planar or not: the mirror uses the plane through the face's
/// centre with the face normal at the middle of its parameter range.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MirrorPlane {
    /// A planar BRepFace.
    BRepFace(FaceId),
    /// A ConstructionPlane.
    ConstructionPlane(PlaneId),
}

// ---------------------------------------------------------------------------
// The request builder (§4.1)
// ---------------------------------------------------------------------------

/// The mirror request builder (§4.1): the input entities, the mirror plane, the
/// compute option, the combine flag and the stitch tolerance.
///
/// Defaults (§4.1): `patternComputeOption` AdjustPatternCompute, `isCombine`
/// false, `stitchTolerance` `ValueInput::Real(0.01)`; `targetBaseFeature` null.
#[derive(Clone, Debug)]
pub struct MirrorFeatureInput {
    /// `inputEntities` (§4.1): all one kind, or exactly one construction entity.
    pub(crate) input_entities: Vec<MirrorEntity>,
    /// `mirrorPlane` (§4.1): a planar BRepFace or a ConstructionPlane.
    pub(crate) mirror_plane: MirrorPlane,
    /// `patternComputeOption` (§4.1): default AdjustPatternCompute (2). Used
    /// only when mirroring features; ignored in direct modeling.
    pub(crate) pattern_compute_option: PatternComputeOptions,
    /// `targetBaseFeature` (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
    /// `isCombine` (§4.1): union or stitch the mirrored bodies with the
    /// originals where they touch within `stitchTolerance`; default false.
    /// Ignored unless the inputs are bodies.
    pub(crate) is_combine: bool,
    /// `stitchTolerance` (§4.1): length in cm; default 0.01. The setter rejects
    /// a null ValueInput with code 3 and performs no range or unit check at set
    /// time.
    pub(crate) stitch_tolerance: ValueInput,
}

impl Default for MirrorFeatureInput {
    fn default() -> Self {
        Self {
            input_entities: Vec::new(),
            mirror_plane: MirrorPlane::ConstructionPlane(PlaneId(0)),
            pattern_compute_option: PatternComputeOptions::AdjustPatternCompute,
            target_base_feature: None,
            is_combine: false,
            stitch_tolerance: ValueInput::Real(DEFAULT_STITCH_TOLERANCE),
        }
    }
}

impl MirrorFeatureInput {
    /// A fresh input with the §4.1 constructor defaults.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `inputEntities` (get, §4.1).
    #[must_use]
    pub fn input_entities(&self) -> &[MirrorEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set, §4.1): a null list fails with code 3 (§24.7
    /// general rule); the same-kind validation runs (§4.1).
    pub fn set_input_entities(
        &mut self,
        entities: Option<Vec<MirrorEntity>>,
    ) -> Result<(), FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        validate_mirror_entity_kinds(&entities)?;
        self.input_entities = entities;
        Ok(())
    }

    /// `mirrorPlane` (get, §4.1).
    #[must_use]
    pub const fn mirror_plane(&self) -> &MirrorPlane {
        &self.mirror_plane
    }

    /// `mirrorPlane` (set, §4.1): a null plane fails with code 3 (§24.7 general
    /// rule).
    pub fn set_mirror_plane(&mut self, plane: Option<MirrorPlane>) -> Result<(), FeatureError> {
        let Some(plane) = plane else {
            return Err(FeatureError::NullArgument("mirrorPlane"));
        };
        self.mirror_plane = plane;
        Ok(())
    }

    /// `patternComputeOption` (get, §4.1): default AdjustPatternCompute.
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// `patternComputeOption` (set, §4.1): delegates to the raw setter, so the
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

    /// `isCombine` (get, §4.1): default false.
    #[must_use]
    pub const fn is_combine(&self) -> bool {
        self.is_combine
    }

    /// `isCombine` (set, §4.1): default false.
    pub const fn set_is_combine(&mut self, is_combine: bool) {
        self.is_combine = is_combine;
    }

    /// `stitchTolerance` (get, §4.1): default 0.01 cm.
    #[must_use]
    pub const fn stitch_tolerance(&self) -> &ValueInput {
        &self.stitch_tolerance
    }

    /// `stitchTolerance` (set, §4.1): a null ValueInput fails with code 3; no
    /// range or unit check happens at set time (§24.7 general rule).
    pub fn set_stitch_tolerance(
        &mut self,
        tolerance: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(tolerance) = tolerance else {
            return Err(FeatureError::NullArgument("stitchTolerance"));
        };
        self.stitch_tolerance = tolerance;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Stored mirror state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric mirror feature (§4.1). Direct features have
/// no state (§6.3 state pattern): their state readbacks return null.
#[derive(Clone, Debug)]
pub struct MirrorState {
    input_entities: Vec<MirrorEntity>,
    mirror_plane: MirrorPlane,
    pattern_compute_option: PatternComputeOptions,
    is_combine: bool,
    /// The stitch-tolerance role parameter(s) allocated at `add`.
    param_ids: Vec<crate::parameter::ParamId>,
    /// The bodies at the feature's timeline position.
    inputs: crate::body_ops::InputSnapshot,
}

impl MirrorState {
    fn new(input: &MirrorFeatureInput) -> Self {
        Self {
            input_entities: input.input_entities.clone(),
            mirror_plane: input.mirror_plane,
            pattern_compute_option: input.pattern_compute_option,
            is_combine: input.is_combine,
            param_ids: Vec::new(),
            inputs: crate::body_ops::InputSnapshot::default(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The input entities (§4.1).
    #[must_use]
    pub fn input_entities(&self) -> &[MirrorEntity] {
        &self.input_entities
    }

    /// Sets the input entities (§4.1, [RB on set]).
    pub fn set_input_entities(&mut self, entities: Vec<MirrorEntity>) {
        self.input_entities = entities;
    }

    /// The mirror plane (§4.1, parametric designs only).
    #[must_use]
    pub const fn mirror_plane(&self) -> &MirrorPlane {
        &self.mirror_plane
    }

    /// Sets the mirror plane (§4.1, [RB on set], parametric designs only).
    pub fn set_mirror_plane(&mut self, plane: MirrorPlane) {
        self.mirror_plane = plane;
    }

    /// The pattern compute option (§4.1).
    #[must_use]
    pub const fn pattern_compute_option(&self) -> PatternComputeOptions {
        self.pattern_compute_option
    }

    /// Sets the pattern compute option (§4.1, [RB on set]).
    pub fn set_pattern_compute_option(&mut self, option: PatternComputeOptions) {
        self.pattern_compute_option = option;
    }

    /// The combine flag (§4.1).
    #[must_use]
    pub const fn is_combine(&self) -> bool {
        self.is_combine
    }

    /// Sets the combine flag (§4.1, [RB on set]).
    pub fn set_is_combine(&mut self, is_combine: bool) {
        self.is_combine = is_combine;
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
fn validate_mirror_entity_kinds(entities: &[MirrorEntity]) -> Result<(), FeatureError> {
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
// The collection (§4.1)
// ---------------------------------------------------------------------------

/// The `MirrorFeatures` collection view (§4.1): `item`, `count`, `createInput`,
/// `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct MirrorFeatures<'a> {
    comp: &'a Component,
}

impl<'a> MirrorFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Mirror features in creation order (§4.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Mirror)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§4.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<MirrorFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(MirrorFeature::new(self.comp, id))
    }

    /// `count` (§4.1): the live Mirror features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§4.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<MirrorFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(MirrorFeature::new(self.comp, id))
    }

    /// §4.1 `createInput(inputEntities, mirrorPlane)`: the entities and the
    /// plane are stored through the input. The same-kind rule runs here (the
    /// §9.1 precedent). Any face is accepted as the plane.
    #[must_use]
    pub fn create_input(
        input_entities: Vec<MirrorEntity>,
        mirror_plane: MirrorPlane,
    ) -> MirrorFeatureInput {
        let mut input = MirrorFeatureInput::new();
        input.input_entities = input_entities;
        input.mirror_plane = mirror_plane;
        input
    }

    /// §4.1 `createInput` from the raw API: a null entity list fails with code 3
    /// first, then a null plane (argument order; §24.7 general rule), then the
    /// same-kind validation.
    pub fn create_input_raw(
        input_entities: Option<Vec<MirrorEntity>>,
        mirror_plane: Option<MirrorPlane>,
    ) -> Result<MirrorFeatureInput, FeatureError> {
        // The null checks run in argument order: entities, then plane.
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let Some(mirror_plane) = mirror_plane else {
            return Err(FeatureError::NullArgument("mirrorPlane"));
        };
        // The same-kind rule (§4.1).
        validate_mirror_entity_kinds(&input_entities)?;
        Ok(MirrorFeatures::create_input(input_entities, mirror_plane))
    }

    /// §4.1 `add(input)`: creates the mirror. See [`add_mirror`].
    pub fn add(
        comp: &mut Component,
        input: &mut MirrorFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_mirror(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§4.1)
// ---------------------------------------------------------------------------

/// §4.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 2 for an empty entity collection; code 3 for a same-kind violation.
pub fn add_mirror(
    comp: &mut Component,
    input: &MirrorFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_mirror(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The role of the stitch-tolerance parameter: a length.
const MIRROR_ROLES: &[&str] = &["mirrorStitchTolerance"];

/// §3.5: a body or occurrence an active Remove has removed is absent in the
/// current timeline state, so it cannot be mirrored (code 3).
fn check_removed_entities(comp: &Component, entities: &[MirrorEntity]) -> Result<(), FeatureError> {
    comp.check_body_inputs(entities.iter().filter_map(|entity| match entity {
        MirrorEntity::BRepBody(body) => Some(body),
        _ => None,
    }))?;
    comp.check_occurrence_inputs(entities.iter().filter_map(|entity| match entity {
        MirrorEntity::Occurrence(occurrence) => Some(occurrence),
        _ => None,
    }))
}

/// The creation checks and the feature creation (§4.1): an empty entity list
/// fails with code 2, the same-kind rule with code 3; a parametric mirror of
/// faces, bodies or features owns the stitch-tolerance parameter with the
/// input's value; construction-geometry and occurrence mirrors, and direct
/// mirrors, own no parameter. The state is stored on parametric designs only.
fn create_mirror(
    comp: &mut Component,
    input: &MirrorFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let Some(first) = input.input_entities.first() else {
        return Err(FeatureError::InternalValidation(
            "the mirror has no input entities",
        ));
    };
    validate_mirror_entity_kinds(&input.input_entities)?;
    check_removed_entities(comp, &input.input_entities)?;

    // The mirror runs as part of the creation (parametric designs, where it
    // has a state): a mirror whose geometry cannot be built fails the add
    // and leaves no feature behind.
    let mut planned_state = None;
    let mut planned = None;
    if comp.is_parametric_component() {
        let mut state = MirrorState::new(input);
        state.inputs = crate::body_ops::InputSnapshot::capture_all(comp);
        let name = comp.next_feature_name(FeatureClass::Mirror);
        planned = plan_mirror(comp, &state, &name)?;
        planned_state = Some(state);
    }

    let owns_tolerance = comp.is_parametric_component()
        && matches!(
            first,
            MirrorEntity::BRepFace(_) | MirrorEntity::BRepBody(_) | MirrorEntity::Feature(_)
        );
    let roles: &[&'static str] = if owns_tolerance { MIRROR_ROLES } else { &[] };

    // A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Mirror, roles)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Mirror, roles)
    };
    let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
        Some(f) => f.parameters().to_vec(),
        None => {
            return Err(FeatureError::InternalValidation(
                "the fresh mirror feature is not live",
            ));
        }
    };
    if let Some(pid) = param_ids.first() {
        comp.write_value(*pid, &input.stitch_tolerance);
    }

    // The state is stored on parametric designs only (the §6.3 state pattern):
    // a direct feature has no timeline object, so its state readbacks return
    // null.
    if let Some(mut state) = planned_state {
        state.set_param_ids(param_ids);
        comp.set_mirror_state(id, state);
        if let Some((outcome, warn)) = planned {
            apply_mirror(comp, id, outcome, warn)?;
        }
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// The mirror plane: a construction plane's geometry, or the plane through
/// the centre of a face with the face normal at the middle of its parameter
/// range (reversed for a reversed face). `None` when it does not resolve.
fn resolve_mirror_plane(
    comp: &Component,
    inputs: &crate::body_ops::InputSnapshot,
    plane: MirrorPlane,
) -> Option<(cw_math::Point3, cw_math::Vector3)> {
    use cw_math::eval::SurfaceEvaluator;
    match plane {
        MirrorPlane::ConstructionPlane(id) => {
            let p = comp.plane_geometry(id)?;
            Some((p.origin(), p.normal()))
        }
        MirrorPlane::BRepFace(face) => {
            let mut owners = inputs
                .bodies()
                .iter()
                .filter(|(_, b)| b.face(face).is_some());
            let (_, body) = owners.next()?;
            if owners.next().is_some() {
                return None;
            }
            let eval = body.face_evaluator(face)?;
            let range = eval.parametric_range();
            let mid = cw_math::Point2::new(
                0.5 * (range.min.x + range.max.x),
                0.5 * (range.min.y + range.max.y),
            );
            let point = eval.evaluate(mid, 0).ok()?.point;
            let normal = eval.normal_at_parameter(mid).ok()?;
            Some((point, normal))
        }
    }
}

/// The mirror compute: each input body copied in the plane (joined to its
/// source with `isCombine`, kept apart with a warning when the two do not
/// form one body), and each input feature or face set replayed in the
/// plane. `None` when no input resolves to geometry or the plane does not
/// resolve (the handle-only model). The warning message, when one is due,
/// comes back with the outcome.
///
/// # Errors
/// Code 2 when the kernel cannot mirror or combine the geometry; code 3
/// (named `name`) when the faces of a face input enclose nothing to paste.
fn plan_mirror(
    comp: &Component,
    state: &MirrorState,
    name: &str,
) -> Result<Option<(crate::body_ops::BodyOutcome, bool)>, FeatureError> {
    use crate::copy_ops::{Placement, Work, faces_tool, feature_tool};
    let inputs = &state.inputs;
    let Some((origin, normal)) = resolve_mirror_plane(comp, inputs, state.mirror_plane) else {
        return Ok(None);
    };
    let placement = Placement::Mirror(origin, normal);
    let mut work = Work::new(inputs);
    let mut sources = Vec::new();
    let mut warning = false;
    let mut any = false;
    // Faces are replayed per owning body, in the order the bodies first
    // appear.
    let mut face_groups: Vec<(BodyId, Vec<FaceId>)> = Vec::new();
    for entity in &state.input_entities {
        match entity {
            MirrorEntity::BRepBody(b) => {
                let Some(src) = work.body(*b).cloned() else {
                    continue;
                };
                any = true;
                let copy = placement.apply(&src)?;
                if state.is_combine {
                    let joined =
                        crate::body_ops::boolean(&src, &copy, cw_brep::BooleanType::Union)?;
                    match joined {
                        Some(j) if crate::body_ops::lumps(&j).len() == 1 => work.set(*b, &j),
                        _ => {
                            work.add(copy);
                            sources.push(*b);
                            warning = true;
                        }
                    }
                } else {
                    work.add(copy);
                    sources.push(*b);
                }
            }
            MirrorEntity::Feature(f) => {
                let Some(tool) = feature_tool(comp, *f) else {
                    continue;
                };
                any = true;
                let copy = placement.apply(&tool.body)?;
                work.apply(&copy, tool.operation, &tool.targets)?;
            }
            MirrorEntity::BRepFace(face) => {
                let mut owners = inputs
                    .bodies()
                    .iter()
                    .filter(|(_, b)| b.face(*face).is_some());
                let Some((owner, _)) = owners.next() else {
                    continue;
                };
                if owners.next().is_some() {
                    continue;
                }
                match face_groups.iter_mut().find(|(o, _)| o == owner) {
                    Some((_, faces)) => faces.push(*face),
                    None => face_groups.push((*owner, vec![*face])),
                }
            }
            _ => {}
        }
    }
    for (owner, faces) in face_groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        any = true;
        let tool =
            faces_tool(body, owner, &faces)?.ok_or_else(|| crate::copy_ops::no_paste(name))?;
        let copy = placement.apply(&tool.body)?;
        work.apply(&copy, tool.operation, &tool.targets)?;
    }
    if !any {
        return Ok(None);
    }
    Ok(Some((work.outcome(&sources), warning)))
}

/// Applies a planned mirror: a mirror whose combined copy stayed apart
/// carries the warning, naming the feature.
///
/// # Errors
/// Code 2 when a result body cannot be measured.
fn apply_mirror(
    comp: &mut Component,
    id: FeatureId,
    outcome: crate::body_ops::BodyOutcome,
    warn: bool,
) -> Result<(), FeatureError> {
    let (health, message) = if warn {
        let name = comp
            .feature(id)
            .map(|f| f.name().to_string())
            .unwrap_or_default();
        (
            crate::feature::FeatureHealthState::WarningFeatureHealthState,
            format!("Could not join, multiple bodies created.Compute Failed{name}"),
        )
    } else {
        (
            crate::feature::FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
        )
    };
    crate::body_ops::apply_outcome(comp, id, outcome, health, message)?;
    Ok(())
}

/// Runs the mirror compute for a feature from its captured inputs and
/// applies the result.
///
/// # Errors
/// As [`plan_mirror`].
fn run_mirror(comp: &mut Component, id: FeatureId) -> Result<(), FeatureError> {
    let Some(state) = comp.mirror_state(id).cloned() else {
        return Ok(());
    };
    let name = comp
        .feature(id)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    if let Some((outcome, warn)) = plan_mirror(comp, &state, &name)? {
        apply_mirror(comp, id, outcome, warn)?;
    }
    Ok(())
}

/// Recomputes a mirror after an edit: the captured inputs are put back and
/// the mirror runs again; a mirror that no longer builds is marked failed.
fn recompute_mirror(comp: &mut Component, id: FeatureId) {
    let Some(state) = comp.mirror_state(id).cloned() else {
        return;
    };
    if state.inputs.is_empty() {
        return;
    }
    state.inputs.restore(comp, id);
    if let Err(err) = run_mirror(comp, id) {
        comp.set_result_bodies(id, Vec::new());
        if let Some(f) = comp.feature_mut(id) {
            f.compute_health = crate::feature::FeatureHealthState::ErrorFeatureHealthState;
            f.error_or_warning_message = err.message();
        }
    }
}

// ---------------------------------------------------------------------------
// The feature view (§4.1)
// ---------------------------------------------------------------------------

/// The `MirrorFeature` readback surface (§4.1).
#[derive(Clone, Copy, Debug)]
pub struct MirrorFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> MirrorFeature<'a> {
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

    fn state(&self) -> Option<&'a MirrorState> {
        self.comp.mirror_state(self.feature)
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

    /// `inputEntities` (get, §4.1): null for a direct feature (§6.3).
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [MirrorEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `mirrorPlane` (get, §4.1): **parametric designs only** — null for a
    /// direct feature.
    #[must_use]
    pub fn mirror_plane(&self) -> Option<&'a MirrorPlane> {
        self.state().map(MirrorState::mirror_plane)
    }

    /// `patternComputeOption` (get, §4.1): null for a direct feature (§6.3).
    #[must_use]
    pub fn pattern_compute_option(&self) -> Option<PatternComputeOptions> {
        self.state().map(MirrorState::pattern_compute_option)
    }

    /// `isCombine` (get, §4.1): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_combine(&self) -> Option<bool> {
        self.state().map(MirrorState::is_combine)
    }

    /// `stitchTolerance -> ModelParameter` (§4.1): a read-only reference — edit
    /// its value through the parameter. There is no feature-side setter.
    ///
    /// # Errors
    /// Code 2 when the mirror owns no stitch-tolerance parameter (a mirror of
    /// construction geometry or occurrences, or a direct mirror).
    pub fn stitch_tolerance(&self) -> Result<&'a ModelParameter, FeatureError> {
        self.param_by_role("mirrorStitchTolerance")
            .ok_or(FeatureError::InternalValidation(
                "the mirror has no stitch tolerance",
            ))
    }

    /// `patternElements -> PatternElements` (§4.1, §4.6): the mirror's base data
    /// is built with a pattern count of 2 (original + mirror), so two elements
    /// are enumerated; the first (id 0) carries the identity transform.
    #[must_use]
    pub fn pattern_elements(&self) -> Option<PatternElements> {
        let state = self.state()?;
        let mut elements = Vec::new();
        // The pattern count of 2 (original + mirror) §4.1 storage note; the
        // mirror element is placed by the reflection in the mirror plane
        // when the plane resolves.
        let plane = resolve_mirror_plane(self.comp, &state.inputs, state.mirror_plane);
        for id in 0..2u64 {
            let mut element = PatternElement::new(id, self.feature, String::new());
            if id == 1
                && let Some((origin, normal)) = plane
            {
                element = element.with_placement(crate::copy_ops::mirror_matrix(origin, normal));
            }
            elements.push(element);
        }
        Some(PatternElements::new(elements))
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

    // -----------------------------------------------------------------------
    // The gated setters (§4.1): associated functions over the component, the
    // house pattern for feature-side setters (chamfer §8.4 precedent).
    // -----------------------------------------------------------------------

    /// `inputEntities` (set [RB], §4.1): the roll-back gate first (code 3 when
    /// not editable), then the same validation as `createInput`.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<MirrorEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        validate_mirror_entity_kinds(&entities)?;
        // The edit request needs at least one entity, as `add` does.
        if entities.is_empty() {
            return Err(FeatureError::InternalValidation(
                "the mirror has no input entities",
            ));
        }
        check_removed_entities(comp, &entities)?;
        if let Some(s) = comp.mirror_state_mut(feature) {
            s.set_input_entities(entities);
        }
        recompute_mirror(comp, feature);
        Ok(())
    }

    /// `mirrorPlane` (set [RB on set], §4.1): **parametric designs only**. The
    /// roll-back gate first (a direct feature has no timeline object, so the
    /// gate fails with code 3).
    pub fn set_mirror_plane(
        comp: &mut Component,
        feature: FeatureId,
        plane: MirrorPlane,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.mirror_state_mut(feature) {
            s.set_mirror_plane(plane);
        }
        recompute_mirror(comp, feature);
        Ok(())
    }

    /// `patternComputeOption` (set [RB on set], §4.1): the value check runs
    /// first (code 3 above 2, the circular-pattern precedent for the same
    /// enum), then the roll-back gate.
    pub fn set_pattern_compute_option(
        comp: &mut Component,
        feature: FeatureId,
        option: PatternComputeOptions,
    ) -> Result<(), FeatureError> {
        Self::set_pattern_compute_option_raw(comp, feature, option.api_value())
    }

    /// `patternComputeOption` (set [RB on set], §4.1) from the raw API integer:
    /// the value check runs first, then the roll-back gate.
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
        if let Some(s) = comp.mirror_state_mut(feature) {
            s.set_pattern_compute_option(option);
        }
        recompute_mirror(comp, feature);
        Ok(())
    }

    /// `isCombine` (set [RB], §4.1): the roll-back gate first.
    pub fn set_is_combine(
        comp: &mut Component,
        feature: FeatureId,
        is_combine: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.mirror_state_mut(feature) {
            s.set_is_combine(is_combine);
        }
        recompute_mirror(comp, feature);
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
    use crate::{Component, add_mirror};

    fn entities() -> Vec<MirrorEntity> {
        vec![
            MirrorEntity::BRepFace(FaceId::new(0)),
            MirrorEntity::BRepFace(FaceId::new(1)),
        ]
    }

    fn plane() -> MirrorPlane {
        MirrorPlane::ConstructionPlane(PlaneId(0))
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §4.1 defaults: AdjustPatternCompute, isCombine false, stitch tolerance
        // 0.01, no target base feature.
        let input = MirrorFeatureInput::new();
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::AdjustPatternCompute
        );
        assert!(!input.is_combine());
        assert_eq!(
            input.stitch_tolerance(),
            &ValueInput::Real(DEFAULT_STITCH_TOLERANCE)
        );
        assert!(input.target_base_feature().is_none());

        // §4.1 null order (argument order): entities first, then plane (code 3
        // each; §24.7 general rule).
        let err = MirrorFeatures::create_input_raw(None, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = MirrorFeatures::create_input_raw(Some(entities()), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("mirrorPlane")));
    }

    #[test]
    fn create_input_stores_members_and_validates_kinds() {
        let input = MirrorFeatures::create_input(entities(), plane());
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.mirror_plane(), &plane());
        // Chaining the same-kind rule through create_input_raw: a mixed-kind
        // list fails (§4.1).
        let mixed = vec![
            MirrorEntity::BRepFace(FaceId::new(0)),
            MirrorEntity::BRepBody(BodyId::new(0)),
        ];
        let err = MirrorFeatures::create_input_raw(Some(mixed), Some(plane())).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // Two construction entities fail (§4.1: exactly one).
        let two_construction = vec![
            MirrorEntity::ConstructionPlane(PlaneId(0)),
            MirrorEntity::ConstructionAxis(ConstructionAxisId(
                crate::component::ComponentId::NULL,
                0,
            )),
        ];
        let err =
            MirrorFeatures::create_input_raw(Some(two_construction), Some(plane())).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
    }

    #[test]
    fn input_setters_reject_null_and_out_of_range() {
        let mut input = MirrorFeatureInput::new();
        // §24.7 general rule: null entities / plane / stitch tolerance fail with
        // code 3; patternComputeOption above 2 fails with code 3.
        let err = input.set_input_entities(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = input.set_mirror_plane(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("mirrorPlane")));
        let err = input.set_stitch_tolerance(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("stitchTolerance")));
        let err = input.set_pattern_compute_option_raw(3).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternComputeOption")
        ));
        // A non-null/in-range set stores.
        input.set_input_entities(Some(entities())).unwrap();
        input.set_mirror_plane(Some(plane())).unwrap();
        input
            .set_stitch_tolerance(Some(ValueInput::Real(0.02)))
            .unwrap();
        input
            .set_pattern_compute_option(PatternComputeOptions::OptimizedPatternCompute)
            .unwrap();
        assert_eq!(input.input_entities().len(), 2);
        assert_eq!(input.stitch_tolerance(), &ValueInput::Real(0.02));
        assert_eq!(
            input.pattern_compute_option(),
            PatternComputeOptions::OptimizedPatternCompute
        );
    }

    #[test]
    fn add_creates_feature_with_stitch_tolerance_param() {
        let mut comp = Component::new();
        let input = MirrorFeatures::create_input(entities(), plane());
        let id = add_mirror(&mut comp, &input).unwrap();
        let feature = MirrorFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The stitch-tolerance parameter is allocated.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 1);
        assert_eq!(f.class(), FeatureClass::Mirror);
        assert!(
            feature
                .stitch_tolerance()
                .is_ok_and(|p| p.role() == "mirrorStitchTolerance")
        );
        // The state readbacks.
        assert_eq!(feature.input_entities().unwrap().len(), 2);
        assert_eq!(feature.mirror_plane(), Some(&plane()));
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::AdjustPatternCompute)
        );
        assert_eq!(feature.is_combine(), Some(false));
        // The mirror's pattern elements: two (original + mirror).
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(elements.count(), 2);
    }

    #[test]
    fn add_with_mixed_kinds_fails() {
        let mut comp = Component::new();
        // An input whose entity kinds were mixed after createInput fails at add.
        let mut input = MirrorFeatures::create_input(entities(), plane());
        input
            .input_entities
            .push(MirrorEntity::BRepBody(BodyId::new(0)));
        let err = add_mirror(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert_eq!(MirrorFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn direct_design_has_no_state_and_no_parameter() {
        let mut comp = Component::new_direct();
        let input = MirrorFeatures::create_input(entities(), plane());
        let id = add_mirror(&mut comp, &input).unwrap();
        let feature = MirrorFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // §6.3: a direct feature has no state, so its state readbacks are null.
        assert!(feature.input_entities().is_none());
        assert!(feature.mirror_plane().is_none());
        assert!(feature.pattern_compute_option().is_none());
        assert!(feature.is_combine().is_none());
        // A direct mirror owns no parameter, so stitchTolerance fails with
        // code 2.
        let err = feature.stitch_tolerance().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(feature.feature().unwrap().parameters().is_empty());
    }

    #[test]
    fn gated_setters_need_rollback() {
        let mut comp = Component::new();
        let input = MirrorFeatures::create_input(entities(), plane());
        let id = add_mirror(&mut comp, &input).unwrap();
        // The marker is at the end: the feature is not rolled back, so the gated
        // setters fail with code 3 (§1.6).
        let err = MirrorFeature::set_is_combine(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = MirrorFeature::set_mirror_plane(&mut comp, id, plane()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        MirrorFeature::set_is_combine(&mut comp, id, true).unwrap();
        MirrorFeature::set_mirror_plane(&mut comp, id, MirrorPlane::BRepFace(FaceId::new(3)))
            .unwrap();
        let feature = MirrorFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.is_combine(), Some(true));
        assert_eq!(
            feature.mirror_plane(),
            Some(&MirrorPlane::BRepFace(FaceId::new(3)))
        );
    }

    #[test]
    fn pattern_compute_option_setter_range_then_gate_then_stores() {
        let mut comp = Component::new();
        let input = MirrorFeatures::create_input(entities(), plane());
        let id = add_mirror(&mut comp, &input).unwrap();
        // The value check runs before the gate.
        let err = MirrorFeature::set_pattern_compute_option_raw(&mut comp, id, 3).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("patternComputeOption")
        ));
        // An in-range value with the marker at the end fails the gate.
        let err = MirrorFeature::set_pattern_compute_option_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        MirrorFeature::set_pattern_compute_option(
            &mut comp,
            id,
            PatternComputeOptions::IdenticalPatternCompute,
        )
        .unwrap();
        let feature = MirrorFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.pattern_compute_option(),
            Some(PatternComputeOptions::IdenticalPatternCompute)
        );
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let input = MirrorFeatures::create_input(entities(), plane());
        let id = add_mirror(&mut comp, &input).unwrap();
        let view = MirrorFeatures::new(&comp);
        assert_eq!(view.count(), 1);
        // The default name is the class name plus the running number.
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(view.item_by_name(&name).is_some());
        assert!(view.item_by_name("Mirror9999").is_none());
        assert_eq!(view.item(0).unwrap().id(), id);
        // Index out of range fails with code 3 (§1.2).
        let err = view.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn result_features_is_null() {
        let mut comp = Component::new();
        let input = MirrorFeatures::create_input(entities(), plane());
        add_mirror(&mut comp, &input).unwrap();
        // §4.1 (resolved round 3): resultFeatures is null when parametric.
        let feature = MirrorFeatures::new(&comp).item(0).unwrap();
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
        let bodies = vec![
            MirrorEntity::BRepBody(BodyId::new(1)),
            MirrorEntity::BRepBody(gone),
        ];
        let occurrences = vec![MirrorEntity::Occurrence(occurrence)];
        for list in [&bodies, &occurrences] {
            let input = MirrorFeatures::create_input(list.clone(), plane());
            let err = add_mirror(&mut comp, &input).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        let id = add_mirror(
            &mut comp,
            &MirrorFeatures::create_input(entities(), plane()),
        )
        .unwrap();
        comp.roll_to(id).unwrap();
        for list in [&bodies, &occurrences] {
            let err = MirrorFeature::set_input_entities(&mut comp, id, list.clone()).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }

        comp.roll_to(first).unwrap();
        for list in [bodies, occurrences] {
            assert!(add_mirror(&mut comp, &MirrorFeatures::create_input(list, plane())).is_ok());
        }
    }
}
