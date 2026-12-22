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
//! - The feature carries four role parameters (the persisted field names
//!   `rThickness`, `rDepth`, `rDraftAngle`, `rFilletRadius`, the Web
//!   precedent): `thickness` reads its parameter; `depth` is null while the
//!   extent is ToNext; `draftAngle` and `filletRadius` test the backing
//!   value on every read and return null when it is missing or below 10⁻⁸
//!   in magnitude — the parameter itself stays and a handle taken earlier
//!   stays valid (§22.1 items 13/43/58).
//! - Gated feature setters (roll-back, code 3): `curves`, `isSymmetric`,
//!   `isThicknessFromTop`, `isFlipped`, `isDraftDirectionFlipped`,
//!   `draftPullDirection`, `setToNextExtent`, `setDistanceExtent`. Argument
//!   checks run before the gate.
//! - Direct designs have a direct branch: no timeline node, no stored state.
//!
//! The compute ([`compute_rib`]) evaluates the four parameters and sets the
//! feature health: a nonzero draft without a pull direction, or with one
//! (the draft reblend is not available at this layer), gives the error
//! health the §22.1 draft fixture records; a fillet radius alone keeps the
//! feature healthy. The rib solid itself is not built here (`UNCERTAIN.md`).

use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::value_text;
use crate::feature::{Feature, FeatureClass, FeatureHealthState, FeatureId};
use crate::loft::SketchCurveId;
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::same_point;
use crate::sketch_driven::SketchDrivenState;
use crate::web::RibWebExtentTypes;

/// The four role parameters, in allocation order.
const RIB_ROLES: [&str; 4] = ["rThickness", "rDepth", "rDraftAngle", "rFilletRadius"];

// ---------------------------------------------------------------------------
// The entities
// ---------------------------------------------------------------------------

/// A straight sketch curve of a rib profile with its model-space end points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RibCurve {
    /// The sketch curve.
    pub curve: SketchCurveId,
    /// The start point.
    pub start: Point3,
    /// The end point.
    pub end: Point3,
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
    depth: ParamId,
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
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Rib, &RIB_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Rib, &RIB_ROLES)
    };
    let params: Vec<ParamId> = comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
        FeatureError::InternalValidation("the fresh rib is not live"),
    )?;
    let zero = ValueInput::Real(0.0);
    let values = [
        &input.thickness,
        input.depth.as_ref().unwrap_or(&zero),
        input.draft_angle.as_ref().unwrap_or(&zero),
        input.fillet_radius.as_ref().unwrap_or(&zero),
    ];
    for (pid, value) in params.iter().zip(values) {
        if let Some(param) = comp.param_mut(*pid) {
            param.set_expression(&value_text(value));
        }
    }
    if comp.is_parametric_component() {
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
                thickness: params[0],
                depth: params[1],
                draft_angle: params[2],
                fillet_radius: params[3],
            }),
        );
    }
    Ok(id)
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

    /// `thickness`: the thickness parameter. Resolves on both design kinds
    /// (the shared add body allocates the role, the Web precedent).
    #[must_use]
    pub fn thickness(&self) -> Option<&'a ModelParameter> {
        self.comp
            .feature(self.feature)?
            .parameters()
            .iter()
            .filter_map(|pid| self.comp.param(*pid))
            .find(|p| p.role() == RIB_ROLES[0])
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
        let state = self.state()?;
        if state.extent_type == RibWebExtentTypes::ToNextRibWebExtentType {
            return None;
        }
        self.comp.param(state.depth)
    }

    /// `draftAngle`: null when there is no draft (the backing value is
    /// missing or essentially zero).
    #[must_use]
    pub fn draft_angle(&self) -> Option<&'a ModelParameter> {
        self.nonzero(self.state()?.draft_angle)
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
        self.nonzero(self.state()?.fillet_radius)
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
        if let Some(pid) = comp.rib_state(feature).map(|s| s.depth)
            && let Some(param) = comp.param_mut(pid)
        {
            param.set_expression(&value_text(&depth));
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
#[derive(Clone, Debug, PartialEq)]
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
    /// The growth direction of the first curve (curve tangent × sketch-plane
    /// normal, reversed when flipped), when the plane normal is given.
    pub growth: Option<Vector3>,
}

/// Evaluates a parametric rib and records its health on the feature: a
/// nonzero draft gives the error health (§22.1 item 43: health 2 with the
/// draft at 0.02) — without a pull direction there is nothing to draft
/// against, and with one the draft reblend is not available at this layer;
/// a nonpositive thickness is an error too. A fillet radius alone keeps the
/// feature healthy (§22.1 item 43: health 0 with the radius at 0.02).
///
/// `plane_normal` is the sketch-plane normal of the curves (the rib grows
/// along curve tangent × normal).
///
/// # Errors
/// Code 2 when the feature has no stored state; code 6 when a parameter
/// does not evaluate.
pub fn compute_rib(
    comp: &mut Component,
    feature: FeatureId,
    plane_normal: Option<Vector3>,
) -> Result<RibComputed, FeatureError> {
    let state = comp
        .rib_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the rib has no stored state",
        ))?
        .clone();
    let thickness = param_value(comp, state.thickness)?;
    let depth = (state.extent_type == RibWebExtentTypes::DistanceRibWebExtentType)
        .then(|| param_value(comp, state.depth))
        .transpose()?;
    let draft = param_value(comp, state.draft_angle)?;
    let fillet = param_value(comp, state.fillet_radius)?;
    let draft_angle = (!essentially_zero(draft)).then_some(draft);
    let fillet_radius = (!essentially_zero(fillet)).then_some(fillet);
    let (health, message) = if thickness <= 0.0 {
        (
            FeatureHealthState::ErrorFeatureHealthState,
            "the rib thickness must be positive",
        )
    } else if draft_angle.is_some() && state.draft_pull_direction.is_none() {
        (
            FeatureHealthState::ErrorFeatureHealthState,
            "a rib draft needs a pull direction",
        )
    } else if draft_angle.is_some() {
        (
            FeatureHealthState::ErrorFeatureHealthState,
            "the rib draft could not be applied",
        )
    } else {
        (FeatureHealthState::HealthyFeatureHealthState, "")
    };
    if let Some(f) = comp.feature_mut(feature) {
        f.compute_health = health;
        f.error_or_warning_message = message.to_owned();
    }
    let growth = plane_normal.and_then(|n| {
        let c = state.curves.first()?;
        let g = (c.end - c.start).cross(n).try_normalized()?;
        Some(if state.is_flipped { -g } else { g })
    });
    Ok(RibComputed {
        health,
        thickness,
        depth,
        draft_angle,
        fillet_radius,
        growth,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};

    fn line(i: u64, a: (f64, f64), b: (f64, f64)) -> RibCurve {
        RibCurve {
            curve: SketchCurveId(ComponentId::NULL, i),
            start: Point3::new(a.0, 0.0, a.1),
            end: Point3::new(b.0, 0.0, b.1),
        }
    }

    fn input() -> RibFeatureInput {
        RibFeatures::create_input(
            Some(vec![line(1, (-1.0, 1.5), (1.0, 1.5))]),
            Some(ValueInput::Real(0.2)),
            Some(BodyId::new(3)),
        )
        .unwrap()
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
        let mut comp = Component::new();
        let id = add_rib(&mut comp, &i).unwrap();
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.is_thickness_from_top(), Some(true));
        assert!(view.draft_angle().is_some());
        assert!(view.fillet_radius().is_some());
        assert!(view.draft_pull_direction().is_some());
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
        let mut comp = Component::new();
        assert!(matches!(
            add_rib(&mut comp, &i),
            Err(FeatureError::InvalidArgument("curves"))
        ));
        assert_eq!(RibFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn the_four_role_parameters_and_the_getters() {
        let mut comp = Component::new();
        let id = add_rib(&mut comp, &input()).unwrap();
        assert_eq!(comp.feature(id).unwrap().name(), "Rib1");
        let roles: Vec<&str> = comp
            .feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| comp.param(*p).unwrap().role())
            .collect();
        assert_eq!(roles, RIB_ROLES);
        let view = RibFeature::new(&comp, id);
        assert_eq!(view.thickness().unwrap().expression(), "0.2");
        assert!(view.depth().is_none(), "ToNext hides the depth");
        assert!(view.draft_angle().is_none());
        assert!(view.fillet_radius().is_none());
        assert!(view.draft_pull_direction().is_none());
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::ToNextRibWebExtentType)
        );
    }

    #[test]
    fn the_draft_and_radius_fixture() {
        // §22.1 item 43: set draft then radius to 0.02 through their backing
        // parameters: the getters yield handles, health 2 for the draft and
        // 0 for the radius; resetting each to zero restores health 0 and a
        // null getter, the handles taken before stay valid.
        let mut comp = Component::new();
        let id = add_rib(&mut comp, &input()).unwrap();
        let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let draft = RibFeature::new(&comp, id).draft_angle_backing().unwrap();
        let radius = RibFeature::new(&comp, id).fillet_radius_backing().unwrap();
        assert_eq!(
            compute_rib(&mut comp, id, None).unwrap().health,
            FeatureHealthState::HealthyFeatureHealthState
        );

        comp.set_parameter_expression(draft, "0.02", &ctx).unwrap();
        let handle = RibFeature::new(&comp, id)
            .draft_angle()
            .unwrap()
            .name()
            .to_owned();
        let computed = compute_rib(&mut comp, id, None).unwrap();
        assert_eq!(computed.health, FeatureHealthState::ErrorFeatureHealthState);
        assert_eq!(
            comp.feature(id).unwrap().health_state(),
            FeatureHealthState::ErrorFeatureHealthState
        );
        comp.set_parameter_expression(draft, "0", &ctx).unwrap();
        assert!(RibFeature::new(&comp, id).draft_angle().is_none());
        assert_eq!(
            comp.param(draft).unwrap().name(),
            handle,
            "the handle stays valid"
        );
        assert_eq!(
            compute_rib(&mut comp, id, None).unwrap().health,
            FeatureHealthState::HealthyFeatureHealthState
        );

        comp.set_parameter_expression(radius, "0.02", &ctx).unwrap();
        assert!(RibFeature::new(&comp, id).fillet_radius().is_some());
        let computed = compute_rib(&mut comp, id, None).unwrap();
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
        let mut comp = Component::new();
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
    fn the_growth_direction_follows_tangent_cross_normal() {
        let mut comp = Component::new();
        let id = add_rib(&mut comp, &input()).unwrap();
        // The curve runs +X in the XZ sketch plane (normal −Y): +X × −Y = −Z.
        let n = Vector3::new(0.0, -1.0, 0.0);
        let g = compute_rib(&mut comp, id, Some(n)).unwrap().growth.unwrap();
        assert!((g.z + 1.0).abs() < 1e-12);
        comp.roll_to(id).unwrap();
        RibFeature::set_is_flipped(&mut comp, id, true).unwrap();
        let g = compute_rib(&mut comp, id, Some(n)).unwrap().growth.unwrap();
        assert!((g.z - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_gated_setters() {
        let mut comp = Component::new();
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
    fn a_direct_design_keeps_parameters_but_no_state() {
        let mut comp = Component::new_direct();
        let id = add_rib(&mut comp, &input()).unwrap();
        assert_eq!(comp.feature(id).unwrap().parameters().len(), 4);
        let view = RibFeatures::new(&comp).item(0).unwrap();
        assert!(view.curves().is_none());
        assert_eq!(view.thickness().unwrap().expression(), "0.2");
        assert!(view.draft_angle().is_none());
        assert!(matches!(
            compute_rib(&mut comp, id, None),
            Err(FeatureError::InternalValidation(_))
        ));
    }
}
