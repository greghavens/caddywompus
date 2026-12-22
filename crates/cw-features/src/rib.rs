//! `rib.rs`: the rib family (M-Z §9.2; Web, §20, is its sibling in
//! `web.rs`).
//!
//! `RibFeatures` / `RibFeature` / `RibFeatureInput`. The settled contracts:
//!
//! - `createInput(curves, thickness, targetBody)`: null checks in argument
//!   order, code 3 each. The curves must form one connected chain.
//! - Input defaults: `isSymmetric` true, `isThicknessFromTop` false,
//!   `extentType` ToNext, `isFlipped` false (the rib grows along curve
//!   tangent × sketch-plane normal; true grows the other way), `draftAngle`
//!   and `filletRadius` 0, `draftPullDirection` null,
//!   `isDraftDirectionFlipped` false.
//! - The Plastic Design Tools entitlement test of the original is licensing
//!   and excluded: `isThicknessFromTop`, the draft members and
//!   `filletRadius` are always allowed.
//! - The parameters carry the roles `Thickness`, `Depth` (created only for
//!   the Distance extent), `DraftAngle` and `FilletRadius`: `depth` is null
//!   while the extent is ToNext; `draftAngle` and `filletRadius` test the
//!   backing value on every read and return null when it is below 10⁻⁸ in
//!   magnitude — the parameter itself stays and a handle taken earlier
//!   stays valid (§22.1 items 13/43/58).
//! - Gated feature setters (roll-back, code 3): `curves`, `isSymmetric`,
//!   `isThicknessFromTop`, `isFlipped`, `isDraftDirectionFlipped`,
//!   `draftPullDirection`, `setToNextExtent`, `setDistanceExtent`. Argument
//!   checks run before the gate.
//! - `add` refuses a thickness at or below zero, a Distance depth at or
//!   below zero and a nonzero draft without a pull direction (code 3), then
//!   runs the build: a failed build fails `add` with code 3. A direct design
//!   gets a feature with no parametric record: its parameter getters return
//!   null with code 2.
//!
//! The build: the curves are thickened along the sketch normal (half each
//! side when symmetric, the full thickness on the normal side otherwise),
//! swept along the growth direction to the diagonal of the target's box
//! (ToNext) or to the depth, the pieces of the sweep outside the target that
//! start at the curves and reach the target are kept, and they are joined
//! to the target. A draft tilts the two thickness faces about the base
//! (where the rib meets the body) or the top (the curves), the rib
//! narrowing along the pull; a draft at or beyond 90° fails, and one that
//! thins the rib to nothing over its height warns. A nonzero draft whose
//! pull reference is lost is an error. The fillet radius is evaluated and
//! kept healthy; the blend itself is not applied to the joined body.

use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::value_text;
use crate::feature::{Feature, FeatureClass, FeatureHealthState, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{POINT_TOL, ShellSpec, newell, same_point};
use crate::sketch_driven::SketchDrivenState;
use crate::web::RibWebExtentTypes;

/// The role of the thickness parameter.
const THICKNESS_ROLE: &str = "Thickness";
/// The role of the depth parameter (created for the Distance extent only).
const DEPTH_ROLE: &str = "Depth";
/// The role of the draft-angle parameter.
const DRAFT_ROLE: &str = "DraftAngle";
/// The role of the fillet-radius parameter.
const FILLET_ROLE: &str = "FilletRadius";

// ---------------------------------------------------------------------------
// The entities
// ---------------------------------------------------------------------------

/// A straight sketch curve of a rib profile (raw handle, the sketch-point
/// precedent of the scale family) with its model-space end points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RibCurve {
    /// The sketch curve handle.
    pub id: u64,
    /// The start point.
    pub start: Point3,
    /// The end point.
    pub end: Point3,
    /// The unit normal of the curve's sketch plane.
    pub normal: Vector3,
}

/// The draft pull direction: a planar face or a construction plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RibPullDirection {
    /// A planar face of a registered body.
    Face {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
    /// A construction plane and its normal.
    ConstructionPlane {
        /// The handle.
        plane: PlaneId,
        /// The normal.
        normal: Vector3,
    },
}

impl RibPullDirection {
    /// The pull vector: the entity normal, negated when flipped. `None` when
    /// the entity does not resolve or is not flat.
    #[must_use]
    pub fn vector(&self, comp: &Component, flipped: bool) -> Option<Vector3> {
        let n = match *self {
            Self::ConstructionPlane { normal, .. } => normal.try_normalized()?,
            Self::Face { body, face } => match &comp.body_geometry(body)?.face(face)?.surface {
                cw_geom::Surface::Plane(plane) => plane.normal().try_normalized()?,
                _ => return None,
            },
        };
        Some(if flipped { -n } else { n })
    }
}

/// Whether the curves form one connected chain (each curve meets the next,
/// in either orientation).
#[must_use]
pub fn is_one_chain(curves: &[RibCurve]) -> bool {
    if curves.is_empty() {
        return false;
    }
    let mut tail: Option<Point3> = None;
    for (i, c) in curves.iter().enumerate() {
        match tail {
            None => {
                // The first curve's free end is decided by the second.
                tail = Some(match curves.get(i + 1) {
                    Some(n) if same_point(c.start, n.start) || same_point(c.start, n.end) => {
                        c.start
                    }
                    _ => c.end,
                });
            }
            Some(t) => {
                if same_point(c.start, t) {
                    tail = Some(c.end);
                } else if same_point(c.end, t) {
                    tail = Some(c.start);
                } else {
                    return false;
                }
            }
        }
    }
    true
}

// ---------------------------------------------------------------------------
// The input (M-Z §9.2)
// ---------------------------------------------------------------------------

/// The `RibFeatureInput` request object.
#[derive(Clone, Debug)]
pub struct RibFeatureInput {
    curves: Vec<RibCurve>,
    thickness: ValueInput,
    target_body: BodyId,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    extent_type: RibWebExtentTypes,
    depth: Option<ValueInput>,
    is_flipped: bool,
    draft_angle: Option<ValueInput>,
    draft_pull_direction: Option<RibPullDirection>,
    is_draft_direction_flipped: bool,
    fillet_radius: Option<ValueInput>,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
}

impl RibFeatureInput {
    /// `curves` (get).
    #[must_use]
    pub fn curves(&self) -> &[RibCurve] {
        &self.curves
    }

    /// `curves` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null list.
    pub fn set_curves(&mut self, curves: Option<Vec<RibCurve>>) -> Result<(), FeatureError> {
        self.curves = curves.ok_or(FeatureError::NullArgument("curves"))?;
        Ok(())
    }

    /// `thickness` (get).
    #[must_use]
    pub const fn thickness(&self) -> &ValueInput {
        &self.thickness
    }

    /// `thickness` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null thickness.
    pub fn set_thickness(&mut self, thickness: Option<ValueInput>) -> Result<(), FeatureError> {
        self.thickness = thickness.ok_or(FeatureError::NullArgument("thickness"))?;
        Ok(())
    }

    /// `targetBody` (get).
    #[must_use]
    pub const fn target_body(&self) -> BodyId {
        self.target_body
    }

    /// `targetBody` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null body.
    pub fn set_target_body(&mut self, body: Option<BodyId>) -> Result<(), FeatureError> {
        self.target_body = body.ok_or(FeatureError::NullArgument("targetBody"))?;
        Ok(())
    }

    /// `isSymmetric` (get): true by default.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set).
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// `isThicknessFromTop` (get): false by default.
    #[must_use]
    pub const fn is_thickness_from_top(&self) -> bool {
        self.is_thickness_from_top
    }

    /// `isThicknessFromTop` (set): always allowed (the entitlement test is
    /// excluded).
    pub const fn set_is_thickness_from_top(&mut self, from_top: bool) {
        self.is_thickness_from_top = from_top;
    }

    /// `extentType` (read-only): ToNext by default.
    #[must_use]
    pub const fn extent_type(&self) -> RibWebExtentTypes {
        self.extent_type
    }

    /// `setToNextExtent()`.
    pub fn set_to_next_extent(&mut self) -> bool {
        self.extent_type = RibWebExtentTypes::ToNextRibWebExtentType;
        true
    }

    /// `setDistanceExtent(depth)`: null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null depth.
    pub fn set_distance_extent(&mut self, depth: Option<ValueInput>) -> Result<bool, FeatureError> {
        self.depth = Some(depth.ok_or(FeatureError::NullArgument("depth"))?);
        self.extent_type = RibWebExtentTypes::DistanceRibWebExtentType;
        Ok(true)
    }

    /// `depth` (read-only): meaningful only for the Distance extent.
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// `isFlipped` (get): false by default.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped` (set).
    pub const fn set_is_flipped(&mut self, flipped: bool) {
        self.is_flipped = flipped;
    }

    /// `draftAngle` (get): `None` stands for the default 0.
    #[must_use]
    pub const fn draft_angle(&self) -> Option<&ValueInput> {
        self.draft_angle.as_ref()
    }

    /// `draftAngle` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null angle.
    pub fn set_draft_angle(&mut self, angle: Option<ValueInput>) -> Result<(), FeatureError> {
        self.draft_angle = Some(angle.ok_or(FeatureError::NullArgument("draftAngle"))?);
        Ok(())
    }

    /// `draftPullDirection` (get): null by default.
    #[must_use]
    pub const fn draft_pull_direction(&self) -> Option<RibPullDirection> {
        self.draft_pull_direction
    }

    /// `draftPullDirection` (set).
    pub const fn set_draft_pull_direction(&mut self, direction: Option<RibPullDirection>) {
        self.draft_pull_direction = direction;
    }

    /// `isDraftDirectionFlipped` (get): false by default.
    #[must_use]
    pub const fn is_draft_direction_flipped(&self) -> bool {
        self.is_draft_direction_flipped
    }

    /// `isDraftDirectionFlipped` (set).
    pub const fn set_is_draft_direction_flipped(&mut self, flipped: bool) {
        self.is_draft_direction_flipped = flipped;
    }

    /// `filletRadius` (get): `None` stands for the default 0.
    #[must_use]
    pub const fn fillet_radius(&self) -> Option<&ValueInput> {
        self.fillet_radius.as_ref()
    }

    /// `filletRadius` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null radius.
    pub fn set_fillet_radius(&mut self, radius: Option<ValueInput>) -> Result<(), FeatureError> {
        self.fillet_radius = Some(radius.ok_or(FeatureError::NullArgument("filletRadius"))?);
        Ok(())
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }

    /// `creationOccurrence` (get).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }
}

// ---------------------------------------------------------------------------
// The stored state
// ---------------------------------------------------------------------------

/// The stored state of a parametric rib.
#[derive(Clone, Debug)]
pub struct RibState {
    curves: Vec<RibCurve>,
    target_body: BodyId,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    extent_type: RibWebExtentTypes,
    is_flipped: bool,
    draft_pull_direction: Option<RibPullDirection>,
    is_draft_direction_flipped: bool,
    thickness: ParamId,
    depth: Option<ParamId>,
    draft_angle: ParamId,
    fillet_radius: ParamId,
}

impl RibState {
    /// The curves.
    #[must_use]
    pub fn curves(&self) -> &[RibCurve] {
        &self.curves
    }

    /// The target body.
    #[must_use]
    pub const fn target_body(&self) -> BodyId {
        self.target_body
    }
}

impl Component {
    /// The stored state of a live parametric rib feature.
    #[must_use]
    pub fn rib_state(&self, id: FeatureId) -> Option<&RibState> {
        match self.sketch_driven_state(id)? {
            SketchDrivenState::Rib(state) => Some(state),
            _ => None,
        }
    }

    fn rib_state_mut(&mut self, id: FeatureId) -> Option<&mut RibState> {
        match self.sketch_driven_state_mut(id)? {
            SketchDrivenState::Rib(state) => Some(state),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The collection (M-Z §9.2)
// ---------------------------------------------------------------------------

/// The `RibFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct RibFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RibFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Rib)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<RibFeature<'a>, FeatureError> {
        let &id = self.live_ids().get(index).ok_or(FeatureError::BadIndex)?;
        Ok(RibFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RibFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(RibFeature::new(self.comp, id))
    }

    /// `createInput(curves, thickness, targetBody)`: null → code 3 in
    /// argument order; the input carries the constructor defaults.
    ///
    /// # Errors
    /// Code 3 for a null argument.
    pub fn create_input(
        curves: Option<Vec<RibCurve>>,
        thickness: Option<ValueInput>,
        target_body: Option<BodyId>,
    ) -> Result<RibFeatureInput, FeatureError> {
        let curves = curves.ok_or(FeatureError::NullArgument("curves"))?;
        let thickness = thickness.ok_or(FeatureError::NullArgument("thickness"))?;
        let target_body = target_body.ok_or(FeatureError::NullArgument("targetBody"))?;
        Ok(RibFeatureInput {
            curves,
            thickness,
            target_body,
            is_symmetric: true,
            is_thickness_from_top: false,
            extent_type: RibWebExtentTypes::ToNextRibWebExtentType,
            depth: None,
            is_flipped: false,
            draft_angle: None,
            draft_pull_direction: None,
            is_draft_direction_flipped: false,
            fillet_radius: None,
            target_base_feature: None,
            creation_occurrence: None,
        })
    }
}

/// `RibFeatures.createInput` with the failure recorded in the last-error
/// sink.
///
/// # Errors
/// As [`RibFeatures::create_input`].
pub fn create_rib_input(
    curves: Option<Vec<RibCurve>>,
    thickness: Option<ValueInput>,
    target_body: Option<BodyId>,
) -> Result<RibFeatureInput, FeatureError> {
    RibFeatures::create_input(curves, thickness, target_body).inspect_err(record_feature_error)
}

// ---------------------------------------------------------------------------
// The add path
// ---------------------------------------------------------------------------

/// `RibFeatures.add(input)` (§9.2): creates the feature with its four role
/// parameters (on both design kinds, the Web precedent); the state is stored
/// on parametric designs only.
///
/// # Errors
/// Code 3 for curves that do not form one chain, a removed target body or
/// creation occurrence, or a pull direction that is not flat.
pub fn add_rib(comp: &mut Component, input: &RibFeatureInput) -> Result<FeatureId, FeatureError> {
    create_rib(comp, input).inspect_err(record_feature_error)
}

fn create_rib(comp: &mut Component, input: &RibFeatureInput) -> Result<FeatureId, FeatureError> {
    if !is_one_chain(&input.curves) {
        return Err(FeatureError::InvalidArgument("curves"));
    }
    comp.check_body_inputs(&[input.target_body])?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    if let Some(pull) = input.draft_pull_direction
        && pull.vector(comp, false).is_none()
    {
        return Err(FeatureError::InvalidArgument("draftPullDirection"));
    }
    let thickness = input_value(comp, &input.thickness, "cm")?;
    if thickness <= 0.0 {
        return Err(FeatureError::InvalidArgument("thickness"));
    }
    let distance = input.extent_type == RibWebExtentTypes::DistanceRibWebExtentType;
    let depth = match (&input.depth, distance) {
        (Some(d), true) => Some(input_value(comp, d, "cm")?),
        (None, true) => return Err(FeatureError::InvalidArgument("depth")),
        _ => None,
    };
    if depth.is_some_and(|d| d <= 0.0) {
        return Err(FeatureError::InvalidArgument("depth"));
    }
    let draft = match &input.draft_angle {
        Some(v) => input_value(comp, v, "rad")?,
        None => 0.0,
    };
    if !essentially_zero(draft) && input.draft_pull_direction.is_none() {
        return Err(FeatureError::InvalidArgument("draftPullDirection"));
    }
    let fillet = match &input.fillet_radius {
        Some(v) => input_value(comp, v, "cm")?,
        None => 0.0,
    };
    // The request builds the rib: a failed build fails add with code 3.
    let request = RibRequest {
        curves: &input.curves,
        target: input.target_body,
        thickness,
        symmetric: input.is_symmetric,
        flipped: input.is_flipped,
        depth,
        draft: (!essentially_zero(draft)).then_some(draft),
        pull: input
            .draft_pull_direction
            .and_then(|p| p.vector(comp, input.is_draft_direction_flipped)),
        from_top: input.is_thickness_from_top,
        fillet,
    };
    build_rib(comp, &request).map_err(|err| match err {
        FeatureError::Expression(_) | FeatureError::InvalidArgument(_) => err,
        other => FeatureError::RequestFailedRuntime(format!(
            "Failed to create the rib: {}",
            other.message()
        )),
    })?;
    if !comp.is_parametric_component() {
        // The direct branch: the feature exists, with no parametric record
        // behind it.
        return Ok(comp.add_feature_without_timeline(FeatureClass::Rib, &[]));
    }
    let id = comp.add_feature_with_roles(FeatureClass::Rib, &[]);
    let zero = ValueInput::Real(0.0);
    let thickness = comp.allocate_param(THICKNESS_ROLE, &value_text(&input.thickness));
    let depth = input
        .depth
        .as_ref()
        .filter(|_| distance)
        .map(|d| comp.allocate_param(DEPTH_ROLE, &value_text(d)));
    let draft_angle = comp.allocate_param(
        DRAFT_ROLE,
        &value_text(input.draft_angle.as_ref().unwrap_or(&zero)),
    );
    let fillet_radius = comp.allocate_param(
        FILLET_ROLE,
        &value_text(input.fillet_radius.as_ref().unwrap_or(&zero)),
    );
    comp.set_sketch_driven_state(
        id,
        SketchDrivenState::Rib(RibState {
            curves: input.curves.clone(),
            target_body: input.target_body,
            is_symmetric: input.is_symmetric,
            is_thickness_from_top: input.is_thickness_from_top,
            extent_type: input.extent_type,
            is_flipped: input.is_flipped,
            draft_pull_direction: input.draft_pull_direction,
            is_draft_direction_flipped: input.is_draft_direction_flipped,
            thickness,
            depth,
            draft_angle,
            fillet_radius,
        }),
    );
    Ok(id)
}

/// Evaluates a ValueInput in `units` (a real is taken as is).
fn input_value(comp: &Component, value: &ValueInput, units: &str) -> Result<f64, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp.params().evaluate(text, units, &context),
    }
}

// ---------------------------------------------------------------------------
// The feature (M-Z §9.2)
// ---------------------------------------------------------------------------

/// The `RibFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct RibFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

/// Evaluates a parameter in internal units.
fn param_value(comp: &Component, pid: ParamId) -> Result<f64, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    comp.params().value(pid, &context)
}

impl<'a> RibFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a RibState> {
        self.comp.rib_state(self.feature)
    }

    /// The zero-to-null rule (§22.1): the backing parameter when its value
    /// evaluates and is not essentially zero (|v| < 10⁻⁸).
    fn nonzero(&self, pid: ParamId) -> Option<&'a ModelParameter> {
        let value = param_value(self.comp, pid).ok()?;
        if essentially_zero(value) {
            return None;
        }
        self.comp.param(pid)
    }

    /// `curves`: null for a direct feature.
    #[must_use]
    pub fn curves(&self) -> Option<&'a [RibCurve]> {
        self.state().map(|s| s.curves.as_slice())
    }

    /// The parametric record, or code 2 for a direct feature (there is no
    /// parametric feature behind the parameter getters).
    fn parametric(&self) -> Option<&'a RibState> {
        let state = self.state();
        if state.is_none() {
            record_feature_error(&FeatureError::InternalValidation(
                "the rib has no parametric feature",
            ));
        }
        state
    }

    /// `thickness`: the thickness parameter; null with code 2 for a direct
    /// feature.
    #[must_use]
    pub fn thickness(&self) -> Option<&'a ModelParameter> {
        self.comp.param(self.parametric()?.thickness)
    }

    /// `isSymmetric`.
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(|s| s.is_symmetric)
    }

    /// `isThicknessFromTop`.
    #[must_use]
    pub fn is_thickness_from_top(&self) -> Option<bool> {
        self.state().map(|s| s.is_thickness_from_top)
    }

    /// `isFlipped`.
    #[must_use]
    pub fn is_flipped(&self) -> Option<bool> {
        self.state().map(|s| s.is_flipped)
    }

    /// `isDraftDirectionFlipped`.
    #[must_use]
    pub fn is_draft_direction_flipped(&self) -> Option<bool> {
        self.state().map(|s| s.is_draft_direction_flipped)
    }

    /// `extentType` (read-only).
    #[must_use]
    pub fn extent_type(&self) -> Option<RibWebExtentTypes> {
        self.state().map(|s| s.extent_type)
    }

    /// `depth`: null while the extent is ToNext.
    #[must_use]
    pub fn depth(&self) -> Option<&'a ModelParameter> {
        let state = self.parametric()?;
        if state.extent_type == RibWebExtentTypes::ToNextRibWebExtentType {
            return None;
        }
        self.comp.param(state.depth?)
    }

    /// `draftAngle`: null when there is no draft (the backing value is
    /// missing or essentially zero).
    #[must_use]
    pub fn draft_angle(&self) -> Option<&'a ModelParameter> {
        self.nonzero(self.parametric()?.draft_angle)
    }

    /// `draftPullDirection`: null when there is no draft.
    #[must_use]
    pub fn draft_pull_direction(&self) -> Option<RibPullDirection> {
        self.draft_angle()?;
        self.state()?.draft_pull_direction
    }

    /// `filletRadius`: null when there is no fillet (the backing value is
    /// missing or essentially zero).
    #[must_use]
    pub fn fillet_radius(&self) -> Option<&'a ModelParameter> {
        self.nonzero(self.parametric()?.fillet_radius)
    }

    /// The backing draft parameter, whatever its value (the parameter the
    /// zero-to-null getter hides; editing it needs no roll-back).
    #[must_use]
    pub fn draft_angle_backing(&self) -> Option<ParamId> {
        self.state().map(|s| s.draft_angle)
    }

    /// The backing fillet parameter, whatever its value.
    #[must_use]
    pub fn fillet_radius_backing(&self) -> Option<ParamId> {
        self.state().map(|s| s.fillet_radius)
    }

    fn gated(
        comp: &mut Component,
        feature: FeatureId,
        edit: impl FnOnce(&mut RibState),
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.rib_state_mut(feature) {
            edit(state);
        }
        Ok(())
    }

    /// `curves` (set, gated): null → code 3 before the gate; curves that do
    /// not form one chain → code 3 after it.
    ///
    /// # Errors
    /// Code 3 as above, or for a feature that cannot be edited.
    pub fn set_curves(
        comp: &mut Component,
        feature: FeatureId,
        curves: Option<Vec<RibCurve>>,
    ) -> Result<(), FeatureError> {
        let curves = curves.ok_or(FeatureError::NullArgument("curves"))?;
        comp.rollback_state(feature).check()?;
        if !is_one_chain(&curves) {
            return Err(FeatureError::InvalidArgument("curves"));
        }
        Self::gated(comp, feature, |s| s.curves = curves)
    }

    /// `isSymmetric` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        Self::gated(comp, feature, |s| s.is_symmetric = value)
    }

    /// `isThicknessFromTop` (set, gated; always allowed).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_thickness_from_top(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        Self::gated(comp, feature, |s| s.is_thickness_from_top = value)
    }

    /// `isFlipped` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_flipped(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        Self::gated(comp, feature, |s| s.is_flipped = value)
    }

    /// `isDraftDirectionFlipped` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_draft_direction_flipped(
        comp: &mut Component,
        feature: FeatureId,
        value: bool,
    ) -> Result<(), FeatureError> {
        Self::gated(comp, feature, |s| s.is_draft_direction_flipped = value)
    }

    /// `draftPullDirection` (set, gated): a direction that is not flat →
    /// code 3.
    ///
    /// # Errors
    /// Code 3 as above, or for a feature that cannot be edited.
    pub fn set_draft_pull_direction(
        comp: &mut Component,
        feature: FeatureId,
        direction: Option<RibPullDirection>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(d) = direction
            && d.vector(comp, false).is_none()
        {
            return Err(FeatureError::InvalidArgument("draftPullDirection"));
        }
        Self::gated(comp, feature, |s| s.draft_pull_direction = direction)
    }

    /// `setToNextExtent()` (gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_to_next_extent(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        Self::gated(comp, feature, |s| {
            s.extent_type = RibWebExtentTypes::ToNextRibWebExtentType;
        })?;
        Ok(true)
    }

    /// `setDistanceExtent(depth)` (gated): null → code 3 before the gate;
    /// the depth parameter takes the value.
    ///
    /// # Errors
    /// Code 3 for a null depth or a feature that cannot be edited.
    pub fn set_distance_extent(
        comp: &mut Component,
        feature: FeatureId,
        depth: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let depth = depth.ok_or(FeatureError::NullArgument("depth"))?;
        comp.rollback_state(feature).check()?;
        match comp.rib_state(feature).map(|s| s.depth) {
            Some(Some(pid)) => {
                if let Some(param) = comp.param_mut(pid) {
                    param.set_expression(&value_text(&depth));
                }
            }
            Some(None) => {
                // The Distance extent creates its depth parameter.
                let pid = comp.allocate_param(DEPTH_ROLE, &value_text(&depth));
                if let Some(state) = comp.rib_state_mut(feature) {
                    state.depth = Some(pid);
                }
            }
            None => {}
        }
        Self::gated(comp, feature, |s| {
            s.extent_type = RibWebExtentTypes::DistanceRibWebExtentType;
        })?;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// The evaluated rib.
#[derive(Clone, Debug)]
pub struct RibComputed {
    /// The health the compute recorded on the feature.
    pub health: FeatureHealthState,
    /// The thickness (cm).
    pub thickness: f64,
    /// The depth (cm) for a Distance extent.
    pub depth: Option<f64>,
    /// The draft angle (rad), when nonzero.
    pub draft_angle: Option<f64>,
    /// The fillet radius (cm), when nonzero.
    pub fillet_radius: Option<f64>,
    /// The growth direction: the first curve's tangent × its sketch-plane
    /// normal, reversed when flipped.
    pub growth: Vector3,
    /// The target body joined with the rib.
    pub topology: Option<cw_topology::Topology>,
    /// The joined body's volume (cm³).
    pub volume: Option<f64>,
}

/// The inputs of one rib build.
struct RibRequest<'a> {
    curves: &'a [RibCurve],
    target: BodyId,
    thickness: f64,
    symmetric: bool,
    flipped: bool,
    /// The depth of a Distance extent; `None` for ToNext.
    depth: Option<f64>,
    draft: Option<f64>,
    /// The pull vector (the entity normal, negated when flipped).
    pull: Option<Vector3>,
    from_top: bool,
    fillet: f64,
}

/// The built rib: the joined body, its volume and the draft warning.
struct RibBuilt {
    topology: cw_topology::Topology,
    volume: f64,
    thin_draft: bool,
}

/// The growth direction of a chain: the first curve's tangent × its sketch
/// normal, reversed when flipped.
fn growth_of(curves: &[RibCurve], flipped: bool) -> Option<Vector3> {
    let c = curves.first()?;
    let g = (c.end - c.start).cross(c.normal).try_normalized()?;
    Some(if flipped { -g } else { g })
}

/// The strip of every curve swept along `g` by `length`: one hexahedron per
/// curve with its thickness faces tilted by the draft about the hinge
/// distance `hinge` along `g` (the rib narrows toward the pull).
fn rib_tool(
    request: &RibRequest<'_>,
    g: Vector3,
    length: f64,
    hinge: f64,
    drafted: bool,
) -> Result<Vec<crate::csg::Polygon>, FeatureError> {
    use crate::csg::{CsgOp, csg, face_polygons};
    let t = request.thickness;
    let (lo, hi) = if request.symmetric {
        (-t / 2.0, t / 2.0)
    } else {
        (0.0, t)
    };
    let slope = match (request.draft, request.pull) {
        (Some(a), Some(p)) if drafted => {
            if a.abs() >= std::f64::consts::FRAC_PI_2 {
                return Err(FeatureError::RequestFailed(
                    "the rib draft cannot be created",
                ));
            }
            // The base mode negates the pull once more.
            let p = if request.from_top { p } else { -p };
            a.tan() * g.dot(p).signum()
        }
        _ => 0.0,
    };
    let mut tool: Vec<crate::csg::Polygon> = Vec::new();
    for c in request.curves {
        let n = c.normal.normalized();
        // The offsets along n at distance s along g.
        let at = |base: Point3, s: f64, side: f64| {
            let off = if side < 0.0 { lo } else { hi };
            let widen = slope * (s - hinge) * side;
            base + g * s + n * (off + widen)
        };
        let (a, b) = (c.start, c.end);
        let corners = [
            at(a, 0.0, -1.0),
            at(b, 0.0, -1.0),
            at(b, 0.0, 1.0),
            at(a, 0.0, 1.0),
            at(a, length, -1.0),
            at(b, length, -1.0),
            at(b, length, 1.0),
            at(a, length, 1.0),
        ];
        let quads = [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        // Orient every face out of the hexahedron.
        let centre = corners
            .iter()
            .fold(Vector3::new(0.0, 0.0, 0.0), |acc, p| acc + p.as_vector())
            * 0.125;
        let mut piece = Vec::new();
        for q in quads {
            let mut ring: Vec<Point3> = q.iter().map(|&i| corners[i]).collect();
            let mut normal = newell(&ring);
            if normal.dot(ring[0].as_vector() - centre) < 0.0 {
                ring.reverse();
                normal = -normal;
            }
            piece.extend(face_polygons(normal, &[ring]));
        }
        tool = if tool.is_empty() {
            piece
        } else {
            csg(tool, piece, CsgOp::Union)
        };
    }
    Ok(tool)
}

/// Builds the rib: the strip swept along the growth direction (to the
/// diagonal of the target's box for ToNext, to the depth for Distance), the
/// pieces of the sweep outside the target that start at the curves and
/// reach the target kept, and those joined to the target.
fn build_rib(comp: &Component, request: &RibRequest<'_>) -> Result<RibBuilt, FeatureError> {
    use crate::csg::{
        CsgOp, body_polygons, csg, faces_polygons, polygons_to_shells, polygons_to_solid,
    };
    let g = growth_of(request.curves, request.flipped).ok_or(FeatureError::RequestFailed(
        "the rib curves do not give a growth direction",
    ))?;
    let geometry = comp
        .body_geometry(request.target)
        .ok_or(FeatureError::RequestFailed(
            "the rib target body does not resolve",
        ))?;
    let topo = geometry.topology();
    let body = body_polygons(topo, geometry.body_id())?;
    let length = match request.depth {
        Some(d) => d,
        None => {
            // The diagonal of the target's box.
            let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
            let first = points
                .first()
                .copied()
                .unwrap_or(Point3::new(0.0, 0.0, 0.0));
            let (lo, hi) = points.iter().fold((first, first), |(lo, hi), p| {
                (
                    Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            });
            (hi - lo).length()
        }
    };
    let keep = |tool: Vec<crate::csg::Polygon>,
                length: f64|
     -> Result<(Vec<ShellSpec>, f64), FeatureError> {
        let cells = polygons_to_shells(&csg(tool, body.clone(), CsgOp::Subtract))?;
        let starts = |s: &ShellSpec| {
            s.faces.iter().any(|f| {
                f.normal.dot(-g) > 1.0 - 1e-9
                    && request.curves.iter().any(|c| {
                        f.loops
                            .iter()
                            .flatten()
                            .all(|(p, _)| (*p - c.start).dot(g).abs() <= POINT_TOL)
                    })
            })
        };
        // A face of the cell that does not lie on the sweep's own boundary
        // comes from the target: the cell reaches the body.
        let reaches = |s: &ShellSpec| {
            s.faces.iter().any(|f| {
                let p = f.loops[0][0].0;
                let on_sweep_side = f.normal.dot(g).abs() > 1.0 - 1e-9
                    && request.curves.iter().any(|c| {
                        let s0 = (p - c.start).dot(g);
                        s0.abs() <= POINT_TOL || (s0 - length).abs() <= POINT_TOL
                    });
                !on_sweep_side && f.normal.dot(g) > 1e-9
            })
        };
        let kept: Vec<ShellSpec> = cells
            .into_iter()
            .filter(|s| !s.void && starts(s) && reaches(s))
            .collect();
        let extent = kept
            .iter()
            .flat_map(|s| s.faces.iter().flat_map(|f| f.loops.iter().flatten()))
            .map(|(p, _)| (*p - request.curves[0].start).dot(g))
            .fold(0.0_f64, f64::max);
        Ok((kept, extent))
    };
    if let Some(a) = request.draft
        && a.abs() >= std::f64::consts::FRAC_PI_2
    {
        return Err(FeatureError::RequestFailed(
            "the rib draft cannot be created",
        ));
    }
    let (mut kept, extent) = keep(rib_tool(request, g, length, 0.0, false)?, length)?;
    if kept.is_empty() {
        return Err(FeatureError::RequestFailed(
            "the rib cannot be created: the curves must reach the body, or flip the direction",
        ));
    }
    let mut thin_draft = false;
    if let (Some(a), Some(p)) = (request.draft, request.pull) {
        // The draft hinges at the top (the curves) or at the base (where the
        // rib meets the body).
        let hinge = if request.from_top { 0.0 } else { extent };
        let height = (extent * g.dot(p)).abs();
        thin_draft = request.thickness - a.tan().abs() * height <= 0.0;
        // The drafted sweep stops just past the base, before its narrowing
        // side could close up.
        let reach = extent + request.thickness;
        kept = keep(rib_tool(request, g, reach, hinge, true)?, reach)?.0;
        if kept.is_empty() {
            return Err(FeatureError::RequestFailed(
                "the rib draft cannot be created",
            ));
        }
    }
    let pieces: Vec<crate::csg::Polygon> =
        kept.iter().flat_map(|s| faces_polygons(&s.faces)).collect();
    let solid = polygons_to_solid(&csg(body, pieces, CsgOp::Union))?;
    Ok(RibBuilt {
        topology: solid.topology,
        volume: solid.volume,
        thin_draft,
    })
}

/// Computes a parametric rib, records its health on the feature and builds
/// the joined body. A nonzero draft with no pull direction (a lost pull
/// reference) is an error; a draft at or beyond 90° fails the build; a
/// draft that thins the rib to nothing over its height is a warning.
///
/// # Errors
/// Code 2 when the feature has no stored state; code 6 when a parameter
/// does not evaluate.
pub fn compute_rib(comp: &mut Component, feature: FeatureId) -> Result<RibComputed, FeatureError> {
    let state = comp
        .rib_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the rib has no stored state",
        ))?
        .clone();
    let thickness = param_value(comp, state.thickness)?;
    let depth = match (state.extent_type, state.depth) {
        (RibWebExtentTypes::DistanceRibWebExtentType, Some(pid)) => Some(param_value(comp, pid)?),
        _ => None,
    };
    let draft = param_value(comp, state.draft_angle)?;
    let fillet = param_value(comp, state.fillet_radius)?;
    let draft_angle = (!essentially_zero(draft)).then_some(draft);
    let fillet_radius = (!essentially_zero(fillet)).then_some(fillet);
    let growth = growth_of(&state.curves, state.is_flipped).unwrap_or(Vector3::new(0.0, 0.0, 0.0));
    let pull = state
        .draft_pull_direction
        .and_then(|p| p.vector(comp, state.is_draft_direction_flipped));
    let built = if thickness <= 0.0 {
        Err(FeatureError::RequestFailed(
            "the rib thickness must be positive",
        ))
    } else if draft_angle.is_some() && pull.is_none() {
        Err(FeatureError::RequestFailed(
            "the rib draft pull reference is lost",
        ))
    } else {
        build_rib(
            comp,
            &RibRequest {
                curves: &state.curves,
                target: state.target_body,
                thickness,
                symmetric: state.is_symmetric,
                flipped: state.is_flipped,
                depth,
                draft: draft_angle,
                pull,
                from_top: state.is_thickness_from_top,
                fillet,
            },
        )
    };
    let (health, message, topology, volume) = match built {
        Ok(b) if b.thin_draft => (
            FeatureHealthState::WarningFeatureHealthState,
            "the rib draft thins the rib to nothing".to_owned(),
            Some(b.topology),
            Some(b.volume),
        ),
        Ok(b) => (
            FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
            Some(b.topology),
            Some(b.volume),
        ),
        Err(e) => (
            FeatureHealthState::ErrorFeatureHealthState,
            e.message(),
            None,
            None,
        ),
    };
    if let Some(f) = comp.feature_mut(feature) {
        f.compute_health = health;
        f.error_or_warning_message = message;
    }
    Ok(RibComputed {
        health,
        thickness,
        depth,
        draft_angle,
        fillet_radius,
        growth,
        topology,
        volume,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::csg::{CsgOp, csg, faces_polygons, polygons_to_solid};
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use crate::polyhedral::{HalfSpace, convex_planar_faces, convex_polyhedron};
    use cw_brep::BRepBody;

    /// A curve in the sketch plane y = 2 (normal +Y), given as (x, z).
    fn line(i: u64, a: (f64, f64), b: (f64, f64)) -> RibCurve {
        RibCurve {
            id: i,
            start: Point3::new(a.0, 2.0, a.1),
            end: Point3::new(b.0, 2.0, b.1),
            normal: Vector3::new(0.0, 1.0, 0.0),
        }
    }

    fn block(lo: [f64; 3], hi: [f64; 3]) -> Vec<crate::csg::Polygon> {
        let axis = |i: usize| {
            let mut v = [0.0; 3];
            v[i] = 1.0;
            Vector3::new(v[0], v[1], v[2])
        };
        let mut planes = Vec::new();
        for i in 0..3 {
            planes.push(HalfSpace {
                normal: axis(i),
                offset: hi[i],
            });
            planes.push(HalfSpace {
                normal: -axis(i),
                offset: -lo[i],
            });
        }
        let faces = convex_polyhedron(&planes).unwrap();
        faces_polygons(&convex_planar_faces(&faces, &planes))
    }

    /// The open-top hollow box [0,4]² × [0,2] with walls and floor 0.2
    /// thick (volume 8.672), registered as body 3.
    fn hollow_box(comp: &mut Component) -> BodyId {
        let solid = polygons_to_solid(&csg(
            block([0.0, 0.0, 0.0], [4.0, 4.0, 2.0]),
            block([0.2, 0.2, 0.2], [3.8, 3.8, 3.0]),
            CsgOp::Subtract,
        ))
        .unwrap();
        assert!((solid.volume - 8.672).abs() < 1e-9);
        let mut body = BRepBody::new_empty();
        *body.topology_mut() = solid.topology;
        let id = BodyId::new(3);
        comp.register_body_geometry(id, body);
        id
    }

    /// A rib across the cavity at z = 1.5, running −X so that it grows down
    /// (−X × +Y = −Z) to the floor.
    fn input() -> RibFeatureInput {
        RibFeatures::create_input(
            Some(vec![line(1, (3.8, 1.5), (0.2, 1.5))]),
            Some(ValueInput::Real(0.2)),
            Some(BodyId::new(3)),
        )
        .unwrap()
    }

    fn component() -> Component {
        let mut comp = Component::new();
        hollow_box(&mut comp);
        comp
    }

    #[test]
    fn create_input_null_order_and_defaults() {
        assert!(matches!(
            RibFeatures::create_input(None, None, None),
            Err(FeatureError::NullArgument("curves"))
        ));
        assert!(matches!(
            RibFeatures::create_input(Some(vec![]), None, None),
            Err(FeatureError::NullArgument("thickness"))
        ));
        assert!(matches!(
            RibFeatures::create_input(Some(vec![]), Some(ValueInput::Real(0.2)), None),
            Err(FeatureError::NullArgument("targetBody"))
        ));
        clear_last_error();
        create_rib_input(None, None, None).unwrap_err();
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        let i = input();
        assert!(i.is_symmetric());
        assert!(!i.is_thickness_from_top());
        assert_eq!(i.extent_type(), RibWebExtentTypes::ToNextRibWebExtentType);
        assert!(!i.is_flipped());
        assert!(i.draft_angle().is_none());
        assert!(i.draft_pull_direction().is_none());
        assert!(!i.is_draft_direction_flipped());
        assert!(i.fillet_radius().is_none());
        assert!(i.depth().is_none());
    }

    #[test]
    fn the_rib_grows_to_the_floor_and_joins_the_box() {
        // The column under the curve down to the floor: 3.6 × 1.3 × 0.2.
        let mut comp = component();
        let id = add_rib(&mut comp, &input()).unwrap();
        let computed = compute_rib(&mut comp, id).unwrap();
        assert_eq!(
            computed.health,
            FeatureHealthState::HealthyFeatureHealthState
        );
        assert!((computed.volume.unwrap() - (8.672 + 0.936)).abs() < 1e-9);
        assert!((computed.growth.z + 1.0).abs() < 1e-12);
        // One-sided, the full thickness goes on the sketch-normal side.
        comp.roll_to(id).unwrap();
        RibFeature::set_is_symmetric(&mut comp, id, false).unwrap();
        let computed = compute_rib(&mut comp, id).unwrap();
        assert!((computed.volume.unwrap() - (8.672 + 0.936)).abs() < 1e-9);
        // A distance extent stops at the depth.
        RibFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(2.0))).unwrap();
        let computed = compute_rib(&mut comp, id).unwrap();
        assert!((computed.volume.unwrap() - (8.672 + 0.936)).abs() < 1e-9);
    }

    #[test]
    fn a_rib_that_cannot_reach_the_body_fails_add() {
        // Flipped, the rib grows up out of the open top: nothing to reach.
        let mut comp = component();
        let mut i = input();
        i.set_is_flipped(true);
        let err = add_rib(&mut comp, &i).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailedRuntime(_)));
        assert_eq!(RibFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_refuses_a_bad_thickness_depth_or_draft() {
        let mut comp = component();
        let mut i = input();
        i.set_thickness(Some(ValueInput::Real(0.0))).unwrap();
        assert_eq!(
            add_rib(&mut comp, &i).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        let mut i = input();
        i.set_distance_extent(Some(ValueInput::Real(-1.0))).unwrap();
        assert_eq!(
            add_rib(&mut comp, &i).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        let mut i = input();
        i.set_draft_angle(Some(ValueInput::Real(0.02))).unwrap();
        assert!(matches!(
            add_rib(&mut comp, &i),
            Err(FeatureError::InvalidArgument("draftPullDirection"))
        ));
        assert_eq!(RibFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn the_entitled_members_are_always_allowed() {
        let mut i = input();
        i.set_is_thickness_from_top(true);
        i.set_draft_angle(Some(ValueInput::Real(0.02))).unwrap();
        i.set_fillet_radius(Some(ValueInput::Real(0.02))).unwrap();
        i.set_draft_pull_direction(Some(RibPullDirection::ConstructionPlane {
            plane: PlaneId(0),
            normal: Vector3::new(0.0, 0.0, 1.0),
        }));
        assert!(i.is_thickness_from_top());
        let mut comp = component();
        let id = add_rib(&mut comp, &i).unwrap();
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.is_thickness_from_top(), Some(true));
        assert!(view.draft_angle().is_some());
        assert!(view.fillet_radius().is_some());
        assert!(view.draft_pull_direction().is_some());
    }

    #[test]
    fn a_draft_tapers_the_rib_toward_its_top() {
        // Pulled along +Z with the thickness held at the base (the floor),
        // each side face leans in by tan a per unit of height: the section
        // is a trapezoid 0.2 wide at the floor.
        let a = 0.02_f64;
        let mut i = input();
        i.set_draft_angle(Some(ValueInput::Real(a))).unwrap();
        i.set_draft_pull_direction(Some(RibPullDirection::ConstructionPlane {
            plane: PlaneId(0),
            normal: Vector3::new(0.0, 0.0, 1.0),
        }));
        let mut comp = component();
        let id = add_rib(&mut comp, &i).unwrap();
        let computed = compute_rib(&mut comp, id).unwrap();
        assert_eq!(
            computed.health,
            FeatureHealthState::HealthyFeatureHealthState
        );
        let rib = 3.6 * 1.3 * (0.2 - 1.3 * a.tan());
        assert!((computed.volume.unwrap() - (8.672 + rib)).abs() < 1e-9);
        // A draft at 90° cannot be created.
        let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let draft = RibFeature::new(&comp, id).draft_angle_backing().unwrap();
        comp.set_parameter_expression(draft, "90 deg", &ctx)
            .unwrap();
        assert_eq!(
            compute_rib(&mut comp, id).unwrap().health,
            FeatureHealthState::ErrorFeatureHealthState
        );
        // A draft that closes the rib up before it reaches the floor
        // cannot be built.
        comp.set_parameter_expression(draft, "0.2", &ctx).unwrap();
        assert_eq!(
            compute_rib(&mut comp, id).unwrap().health,
            FeatureHealthState::ErrorFeatureHealthState
        );
    }

    #[test]
    fn chains_are_checked_at_add() {
        assert!(is_one_chain(&[
            line(1, (0.0, 0.0), (1.0, 0.0)),
            line(2, (1.0, 0.0), (1.0, 1.0)),
        ]));
        // Reversed orientation still chains.
        assert!(is_one_chain(&[
            line(1, (1.0, 0.0), (0.0, 0.0)),
            line(2, (1.0, 1.0), (1.0, 0.0)),
        ]));
        assert!(!is_one_chain(&[
            line(1, (0.0, 0.0), (1.0, 0.0)),
            line(2, (2.0, 0.0), (3.0, 0.0)),
        ]));
        assert!(!is_one_chain(&[]));
        let mut i = input();
        i.set_curves(Some(vec![
            line(1, (0.0, 0.0), (1.0, 0.0)),
            line(2, (2.0, 0.0), (3.0, 0.0)),
        ]))
        .unwrap();
        let mut comp = component();
        assert!(matches!(
            add_rib(&mut comp, &i),
            Err(FeatureError::InvalidArgument("curves"))
        ));
        assert_eq!(RibFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn the_role_parameters_and_the_getters() {
        let mut comp = component();
        let id = add_rib(&mut comp, &input()).unwrap();
        assert_eq!(comp.feature(id).unwrap().name(), "Rib1");
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.thickness().unwrap().role(), "Thickness");
        assert_eq!(view.thickness().unwrap().expression(), "0.2");
        assert!(view.depth().is_none(), "ToNext has no depth");
        assert!(comp.rib_state(id).unwrap().depth.is_none());
        assert!(view.draft_angle().is_none());
        assert!(view.fillet_radius().is_none());
        assert!(view.draft_pull_direction().is_none());
        assert_eq!(
            comp.param(view.draft_angle_backing().unwrap())
                .unwrap()
                .role(),
            "DraftAngle"
        );
        assert_eq!(
            comp.param(view.fillet_radius_backing().unwrap())
                .unwrap()
                .role(),
            "FilletRadius"
        );
        // A Distance extent creates the depth parameter.
        let mut i = input();
        i.set_distance_extent(Some(ValueInput::Real(2.0))).unwrap();
        let id = add_rib(&mut comp, &i).unwrap();
        let depth = RibFeature::new(&comp, id).depth().unwrap();
        assert_eq!(depth.role(), "Depth");
        assert_eq!(depth.expression(), "2");
    }

    #[test]
    fn the_draft_and_radius_fixture() {
        // §22.1 item 43: set draft then radius to 0.02 through their backing
        // parameters: the getters yield handles, health 2 for the draft (no
        // pull reference) and 0 for the radius; resetting each to zero
        // restores health 0 and a null getter, the handles taken before stay
        // valid.
        let mut comp = component();
        let id = add_rib(&mut comp, &input()).unwrap();
        let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let draft = RibFeature::new(&comp, id).draft_angle_backing().unwrap();
        let radius = RibFeature::new(&comp, id).fillet_radius_backing().unwrap();
        assert_eq!(
            compute_rib(&mut comp, id).unwrap().health,
            FeatureHealthState::HealthyFeatureHealthState
        );
        comp.set_parameter_expression(draft, "0.02", &ctx).unwrap();
        let handle = RibFeature::new(&comp, id)
            .draft_angle()
            .unwrap()
            .name()
            .to_owned();
        let computed = compute_rib(&mut comp, id).unwrap();
        assert_eq!(computed.health, FeatureHealthState::ErrorFeatureHealthState);
        assert_eq!(
            comp.feature(id).unwrap().health_state(),
            FeatureHealthState::ErrorFeatureHealthState
        );
        comp.set_parameter_expression(draft, "0", &ctx).unwrap();
        assert!(RibFeature::new(&comp, id).draft_angle().is_none());
        assert_eq!(comp.param(draft).unwrap().name(), handle);
        assert_eq!(
            compute_rib(&mut comp, id).unwrap().health,
            FeatureHealthState::HealthyFeatureHealthState
        );
        comp.set_parameter_expression(radius, "0.02", &ctx).unwrap();
        assert!(RibFeature::new(&comp, id).fillet_radius().is_some());
        let computed = compute_rib(&mut comp, id).unwrap();
        assert_eq!(
            computed.health,
            FeatureHealthState::HealthyFeatureHealthState
        );
        assert_eq!(computed.fillet_radius, Some(0.02));
        comp.set_parameter_expression(radius, "0", &ctx).unwrap();
        assert!(RibFeature::new(&comp, id).fillet_radius().is_none());
        assert!(comp.param(radius).is_some());
    }

    #[test]
    fn the_zero_threshold_is_strictly_below_1e_minus_8() {
        let mut comp = component();
        let id = add_rib(&mut comp, &input()).unwrap();
        let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let radius = RibFeature::new(&comp, id).fillet_radius_backing().unwrap();
        comp.set_parameter_expression(radius, "0.000000009", &ctx)
            .unwrap();
        assert!(RibFeature::new(&comp, id).fillet_radius().is_none());
        comp.set_parameter_expression(radius, "0.00000001", &ctx)
            .unwrap();
        assert!(RibFeature::new(&comp, id).fillet_radius().is_some());
    }

    #[test]
    fn the_gated_setters() {
        let mut comp = component();
        let id = add_rib(&mut comp, &input()).unwrap();
        let gate = FeatureErrorCode::BadApiCallError;
        assert_eq!(
            RibFeature::set_is_symmetric(&mut comp, id, false)
                .unwrap_err()
                .code(),
            gate
        );
        assert_eq!(
            RibFeature::set_to_next_extent(&mut comp, id)
                .unwrap_err()
                .code(),
            gate
        );
        assert!(matches!(
            RibFeature::set_distance_extent(&mut comp, id, None),
            Err(FeatureError::NullArgument("depth"))
        ));
        assert!(matches!(
            RibFeature::set_curves(&mut comp, id, None),
            Err(FeatureError::NullArgument("curves"))
        ));
        comp.roll_to(id).unwrap();
        assert!(
            RibFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(0.7))).unwrap()
        );
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.depth().unwrap().expression(), "0.7");
        assert_eq!(view.depth().unwrap().role(), "Depth");
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::DistanceRibWebExtentType)
        );
        RibFeature::set_to_next_extent(&mut comp, id).unwrap();
        assert!(RibFeature::new(&comp, id).depth().is_none());
        RibFeature::set_is_symmetric(&mut comp, id, false).unwrap();
        RibFeature::set_is_thickness_from_top(&mut comp, id, true).unwrap();
        RibFeature::set_is_draft_direction_flipped(&mut comp, id, true).unwrap();
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.is_symmetric(), Some(false));
        assert_eq!(view.is_thickness_from_top(), Some(true));
        assert_eq!(view.is_draft_direction_flipped(), Some(true));
        assert!(matches!(
            RibFeature::set_draft_pull_direction(
                &mut comp,
                id,
                Some(RibPullDirection::Face {
                    body: BodyId::new(77),
                    face: FaceId::new(0),
                })
            ),
            Err(FeatureError::InvalidArgument("draftPullDirection"))
        ));
        assert!(matches!(
            RibFeature::set_curves(
                &mut comp,
                id,
                Some(vec![
                    line(1, (0.0, 0.0), (1.0, 0.0)),
                    line(2, (5.0, 0.0), (6.0, 0.0)),
                ])
            ),
            Err(FeatureError::InvalidArgument("curves"))
        ));
    }

    #[test]
    fn a_direct_design_returns_a_feature_whose_parameter_getters_fail() {
        let mut comp = Component::new_direct();
        hollow_box(&mut comp);
        let id = add_rib(&mut comp, &input()).unwrap();
        let view = RibFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert!(view.curves().is_none());
        let reads = [
            view.thickness().is_none(),
            view.depth().is_none(),
            view.draft_angle().is_none(),
            view.fillet_radius().is_none(),
        ];
        assert_eq!(reads, [true; 4]);
        clear_last_error();
        assert!(view.thickness().is_none());
        assert_eq!(
            get_last_error().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert!(matches!(
            compute_rib(&mut comp, id),
            Err(FeatureError::InternalValidation(_))
        ));
    }
}
