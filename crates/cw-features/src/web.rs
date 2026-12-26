//! `web.rs`: the web family model (M-Z §20, the sibling of Rib §9.2).
//!
//! `WebFeatures` / `WebFeature` / `WebFeatureInput` (M-Z §20):
//!
//! - `createInput(curves, thickness, targetBody)` runs the curves, thickness
//!   and target-body setters in that order; each refuses null (code 3) and the
//!   curves setter also refuses an empty list.
//! - The curves are grouped into chains at `add` and at every redefinition:
//!   walking the curves in input order, a curve joins the current chain only
//!   when it and the curve before it are both open and an end of one meets an
//!   end of the other (the same sketch point, or points of one
//!   coincident-constraint group); a closed curve is always its own chain.
//!   All chains belong to one feature; each makes its own web at compute.
//! - `isExtended` defaults to true, `isSymmetric` to true, `isFlipped` and
//!   `isThicknessFromTop` to false, the extent to ToNext; the constructor
//!   stores 0 for the depth, the draft angle and the fillet radius.
//! - The parameters, in order: `Thickness` (length), `Depth` (length, only for
//!   a distance extent), `DraftAngle` (angle) and `FilletRadius` (length). The
//!   feature's draft-angle and fillet-radius reads are null when the value is
//!   below 1e-8 in magnitude; the parameters still exist.
//! - `add` checks, in order: the target base feature; an empty curve list, a
//!   null thickness and a null target body (code 3); chains that cannot be
//!   built (code 2); a thickness of 0 or less and a distance extent with a
//!   depth of 0 or less (code 3).
//! - The default name is `Web` plus the running number.

use cw_topology::BodyId;

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::SketchCurveId;
use crate::parameter::{ModelParameter, ParamId};

// ---------------------------------------------------------------------------
// The RibWebExtentTypes enum (M-Z §20, enum table line 233)
// ---------------------------------------------------------------------------

/// The `RibWebExtentTypes` enum (M-Z §20, line 233): how far a web/rib
/// extends past its profile.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RibWebExtentTypes {
    /// Extends to the next face of the target body (the default, §20).
    #[default]
    ToNextRibWebExtentType = 0,
    /// Extends by a fixed distance (`setDistanceExtent`, §20).
    DistanceRibWebExtentType = 1,
}

impl RibWebExtentTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ToNextRibWebExtentType),
            1 => Some(Self::DistanceRibWebExtentType),
            _ => None,
        }
    }

    /// The shared range check: every value in 0..=1 is in range (§24.7 general
    /// rule for enum setters).
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        matches!(value, 0 | 1)
    }
}

// ---------------------------------------------------------------------------
// The web parameters (§20)
// ---------------------------------------------------------------------------

/// The thickness parameter role.
pub const THICKNESS_ROLE: &str = "Thickness";
/// The depth parameter role (a distance extent only).
pub const DEPTH_ROLE: &str = "Depth";
/// The draft angle parameter role.
pub const DRAFT_ANGLE_ROLE: &str = "DraftAngle";
/// The fillet radius parameter role.
pub const FILLET_RADIUS_ROLE: &str = "FilletRadius";

// ---------------------------------------------------------------------------
// The chain grouping (§20)
// ---------------------------------------------------------------------------

/// Whether a sketch curve is closed.
fn is_closed_curve(geometry: &cw_geom::Curve3D) -> bool {
    matches!(
        geometry.curve_type(),
        cw_geom::Curve3DType::Circle3D | cw_geom::Curve3DType::Ellipse3D
    )
}

/// Whether two open curves meet at an end: one of the four end pairings is
/// the same sketch point or two points of one coincident-constraint group.
fn curves_meet(comp: &Component, a: SketchCurveId, b: SketchCurveId) -> bool {
    let (Some((a0, a1)), Some((b0, b1))) = (comp.sketch_curve_ends(a), comp.sketch_curve_ends(b))
    else {
        return false;
    };
    [(a0, b0), (a0, b1), (a1, b0), (a1, b1)]
        .into_iter()
        .any(|(p, q)| comp.sketch_points_meet(p, q))
}

/// Groups the curves into chains, walking them in input order.
///
/// # Errors
/// Code 2 when a curve does not resolve or no chain results.
pub(crate) fn chain_curves(
    comp: &Component,
    curves: &[SketchCurveId],
) -> Result<Vec<Vec<SketchCurveId>>, FeatureError> {
    let mut chains: Vec<Vec<SketchCurveId>> = Vec::new();
    let mut previous: Option<(SketchCurveId, bool)> = None;
    for curve in curves {
        let Some(geometry) = comp.sketch_curve_geometry(*curve) else {
            return Err(FeatureError::InternalValidation(
                "a web curve does not resolve",
            ));
        };
        let closed = is_closed_curve(geometry);
        let joins = match previous {
            Some((prev, prev_closed)) => !closed && !prev_closed && curves_meet(comp, prev, *curve),
            None => false,
        };
        match chains.last_mut() {
            Some(chain) if joins => chain.push(*curve),
            _ => chains.push(vec![*curve]),
        }
        previous = Some((*curve, closed));
    }
    if chains.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the web curves make no chain",
        ));
    }
    Ok(chains)
}

// ---------------------------------------------------------------------------
// The input object (§20)
// ---------------------------------------------------------------------------

/// The `WebFeatureInput` request object (§20).
///
/// The `extentType` and `depth` members are read-only on the input: they
/// change only through `setToNextExtent` / `setDistanceExtent`.
#[derive(Clone, Debug)]
pub struct WebFeatureInput {
    curves: Vec<SketchCurveId>,
    thickness: Option<ValueInput>,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    is_extended: bool,
    is_flipped: bool,
    extent_type: RibWebExtentTypes,
    depth: ValueInput,
    draft_angle: ValueInput,
    fillet_radius: ValueInput,
    target_body: Option<BodyId>,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
}

impl Default for WebFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl WebFeatureInput {
    /// A fresh input: isSymmetric **true**, isFlipped **false**, isExtended
    /// **true**, isThicknessFromTop **false**, extent **ToNext**, depth, draft
    /// angle and fillet radius 0, no curves, thickness or target body.
    #[must_use]
    pub fn new() -> Self {
        Self {
            curves: Vec::new(),
            thickness: None,
            is_symmetric: true,
            is_thickness_from_top: false,
            is_extended: true,
            is_flipped: false,
            extent_type: RibWebExtentTypes::ToNextRibWebExtentType,
            depth: ValueInput::Real(0.0),
            draft_angle: ValueInput::Real(0.0),
            fillet_radius: ValueInput::Real(0.0),
            target_body: None,
            target_base_feature: None,
            creation_occurrence: None,
        }
    }

    /// `curves` (get, §20): the sketch curves, in order.
    #[must_use]
    pub fn curves(&self) -> &[SketchCurveId] {
        &self.curves
    }

    /// `curves` (set, §20).
    ///
    /// # Errors
    /// Code 3 for a null or empty curve list.
    pub fn set_curves(&mut self, curves: Option<Vec<SketchCurveId>>) -> Result<(), FeatureError> {
        let Some(curves) = curves else {
            return Err(FeatureError::NullArgument("curves"));
        };
        if curves.is_empty() {
            return Err(FeatureError::InvalidArgument("curves"));
        }
        self.curves = curves;
        Ok(())
    }

    /// `thickness` (get, §20): null until a successful set or `createInput`.
    #[must_use]
    pub const fn thickness(&self) -> Option<&ValueInput> {
        self.thickness.as_ref()
    }

    /// `thickness` (set, §20).
    ///
    /// # Errors
    /// Code 3 for a null thickness.
    pub fn set_thickness(&mut self, thickness: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thickness"));
        };
        self.thickness = Some(thickness);
        Ok(())
    }

    /// `isSymmetric` (get, §20): **true** by default.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set, §20).
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// `isThicknessFromTop` (get, §20): **false** by default.
    #[must_use]
    pub const fn is_thickness_from_top(&self) -> bool {
        self.is_thickness_from_top
    }

    /// `isThicknessFromTop` (set, §20).
    pub const fn set_is_thickness_from_top(&mut self, from_top: bool) {
        self.is_thickness_from_top = from_top;
    }

    /// `isExtended` (get, §20): **true** by default.
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.is_extended
    }

    /// `isExtended` (set, §20).
    pub const fn set_is_extended(&mut self, extended: bool) {
        self.is_extended = extended;
    }

    /// `isFlipped` (get, §20): **false** by default; true grows the web
    /// toward the opposite side of the sketch-plane normal.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped` (set, §20).
    pub const fn set_is_flipped(&mut self, flipped: bool) {
        self.is_flipped = flipped;
    }

    /// `extentType` (get, §20): default `ToNextRibWebExtentType`.
    #[must_use]
    pub const fn extent_type(&self) -> RibWebExtentTypes {
        self.extent_type
    }

    /// `depth` (get, §20): the stored depth, 0 by default.
    #[must_use]
    pub const fn depth(&self) -> &ValueInput {
        &self.depth
    }

    /// `draftAngle` (get, §20): the stored value, 0 by default.
    #[must_use]
    pub const fn draft_angle(&self) -> &ValueInput {
        &self.draft_angle
    }

    /// `draftAngle` (set, §20); no range check.
    ///
    /// # Errors
    /// Code 3 for a null draft angle.
    pub fn set_draft_angle(&mut self, draft: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(draft) = draft else {
            return Err(FeatureError::NullArgument("draftAngle"));
        };
        self.draft_angle = draft;
        Ok(())
    }

    /// `filletRadius` (get, §20): the stored value, 0 by default.
    #[must_use]
    pub const fn fillet_radius(&self) -> &ValueInput {
        &self.fillet_radius
    }

    /// `filletRadius` (set, §20); no range check.
    ///
    /// # Errors
    /// Code 3 for a null fillet radius.
    pub fn set_fillet_radius(&mut self, radius: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(radius) = radius else {
            return Err(FeatureError::NullArgument("filletRadius"));
        };
        self.fillet_radius = radius;
        Ok(())
    }

    /// `targetBody` (get, §20): null until a successful set or `createInput`.
    #[must_use]
    pub const fn target_body(&self) -> Option<BodyId> {
        self.target_body
    }

    /// `targetBody` (set, §20).
    ///
    /// # Errors
    /// Code 3 for a null target body.
    pub fn set_target_body(&mut self, body: Option<BodyId>) -> Result<(), FeatureError> {
        let Some(body) = body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        self.target_body = Some(body);
        Ok(())
    }

    /// `targetBaseFeature` (get, §20): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §20): stores the reference; null clears it.
    /// The check runs at `add`.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `creationOccurrence` (get, §20): null by default; input-only.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set, §20): stores the reference.
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `setToNextExtent()` (§20): extent **ToNext**; the stored depth stays.
    pub const fn set_to_next_extent(&mut self) -> bool {
        self.extent_type = RibWebExtentTypes::ToNextRibWebExtentType;
        true
    }

    /// `setDistanceExtent(distance)` (§20): extent **Distance**, depth set.
    ///
    /// # Errors
    /// Code 3 for a null distance.
    pub fn set_distance_extent(
        &mut self,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.extent_type = RibWebExtentTypes::DistanceRibWebExtentType;
        self.depth = distance;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric web feature (M-Z §20). Direct features
/// carry no state (§6.3).
#[derive(Clone, Debug)]
pub struct WebState {
    curves: Vec<SketchCurveId>,
    chains: Vec<Vec<SketchCurveId>>,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    is_extended: bool,
    is_flipped: bool,
    extent_type: RibWebExtentTypes,
    target_body: Option<BodyId>,
}

impl WebState {
    /// The sketch curves (§20).
    #[must_use]
    pub fn curves(&self) -> &[SketchCurveId] {
        &self.curves
    }

    /// The chains the curves were grouped into; each makes its own web.
    #[must_use]
    pub fn chains(&self) -> &[Vec<SketchCurveId>] {
        &self.chains
    }

    /// The symmetric flag (§20).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// The thickness-from-top flag (§20).
    #[must_use]
    pub const fn is_thickness_from_top(&self) -> bool {
        self.is_thickness_from_top
    }

    /// The extended flag (§20).
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.is_extended
    }

    /// The flipped flag (§20).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// The extent type (§20).
    #[must_use]
    pub const fn extent_type(&self) -> RibWebExtentTypes {
        self.extent_type
    }

    /// The target body (§20).
    #[must_use]
    pub const fn target_body(&self) -> Option<BodyId> {
        self.target_body
    }
}

// ---------------------------------------------------------------------------
// The collection view (§20)
// ---------------------------------------------------------------------------

/// The `WebFeatures` collection view (§20).
#[derive(Clone, Copy, Debug)]
pub struct WebFeatures<'a> {
    comp: &'a Component,
}

impl<'a> WebFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Web features in creation order (§20).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Web)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§20).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<WebFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(WebFeature::new(self.comp, id))
    }

    /// `count` (§20): the live Web features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§20): an unknown name is `None` without an error.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<WebFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(WebFeature::new(self.comp, id))
    }

    /// §20 `createInput(curves, thickness, targetBody)`.
    ///
    /// # Errors
    /// Code 3 for an empty curve list.
    pub fn create_input(
        curves: Vec<SketchCurveId>,
        thickness: ValueInput,
        target_body: BodyId,
    ) -> Result<WebFeatureInput, FeatureError> {
        Self::create_input_raw(Some(curves), Some(thickness), Some(target_body))
    }

    /// §20 `createInput` from the raw API: the curves, thickness and target
    /// body setters run in that order.
    ///
    /// # Errors
    /// Code 3 for a null or empty curve list, a null thickness or a null
    /// target body.
    pub fn create_input_raw(
        curves: Option<Vec<SketchCurveId>>,
        thickness: Option<ValueInput>,
        target_body: Option<BodyId>,
    ) -> Result<WebFeatureInput, FeatureError> {
        let mut input = WebFeatureInput::new();
        let result = input
            .set_curves(curves)
            .and_then(|()| input.set_thickness(thickness))
            .and_then(|()| input.set_target_body(target_body));
        match result {
            Ok(()) => Ok(input),
            Err(err) => {
                record_feature_error(&err);
                Err(err)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The add path (§20)
// ---------------------------------------------------------------------------

/// `WebFeatures.add(input)` (§20): creates the web feature.
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_web(comp: &mut Component, input: &WebFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_web(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// A length or angle value in internal units.
fn evaluate(comp: &Component, value: &ValueInput, units: &str) -> Result<f64, FeatureError> {
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => {
            let context = comp.document_units().clone();
            comp.params().evaluate(text, units, &context)
        }
    }
}

/// The feature creation (§20), in check order.
fn create_web(comp: &mut Component, input: &WebFeatureInput) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    if input.curves.is_empty() {
        return Err(FeatureError::InvalidArgument("curves"));
    }
    let Some(thickness) = input.thickness.as_ref() else {
        return Err(FeatureError::NullArgument("thickness"));
    };
    let Some(target_body) = input.target_body else {
        return Err(FeatureError::NullArgument("targetBody"));
    };
    let chains = chain_curves(comp, &input.curves)?;
    if evaluate(comp, thickness, "cm")? <= 0.0 {
        return Err(FeatureError::InvalidArgument("thickness"));
    }
    let distance = input.extent_type == RibWebExtentTypes::DistanceRibWebExtentType;
    if distance && evaluate(comp, &input.depth, "cm")? <= 0.0 {
        return Err(FeatureError::InvalidArgument("depth"));
    }
    // §3.5: a target body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&[target_body])?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;

    let state = WebState {
        curves: input.curves.clone(),
        chains,
        is_symmetric: input.is_symmetric,
        is_thickness_from_top: input.is_thickness_from_top,
        is_extended: input.is_extended,
        is_flipped: input.is_flipped,
        extent_type: input.extent_type,
        target_body: Some(target_body),
    };
    let inputs = crate::body_ops::InputSnapshot::capture(comp, &[target_body]);
    let planned = if inputs.is_empty() {
        None
    } else {
        plan(
            comp,
            &inputs,
            &state,
            evaluate(comp, thickness, "cm")?,
            if distance {
                Some(evaluate(comp, &input.depth, "cm")?)
            } else {
                None
            },
            evaluate(comp, &input.draft_angle, "rad")?,
            evaluate(comp, &input.fillet_radius, "cm")?,
        )?
    };
    let parametric = comp.is_parametric_component();
    let id = if parametric {
        comp.add_feature(FeatureClass::Web)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Web, &[])
    };
    let mut params = vec![allocate(comp, THICKNESS_ROLE, "cm", thickness)];
    if distance {
        params.push(allocate(comp, DEPTH_ROLE, "cm", &input.depth));
    }
    params.push(allocate(comp, DRAFT_ANGLE_ROLE, "rad", &input.draft_angle));
    params.push(allocate(
        comp,
        FILLET_RADIUS_ROLE,
        "cm",
        &input.fillet_radius,
    ));
    if let Some(f) = comp.feature_mut(id) {
        f.param_ids = params;
    }

    if parametric {
        comp.set_web_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

/// Sweep the thickness strip along the sketch normal. The next wall
/// and the two optional end extensions are measured on the original body.
fn plan(
    comp: &Component,
    inputs: &crate::body_ops::InputSnapshot,
    state: &WebState,
    thickness: f64,
    depth: Option<f64>,
    draft: f64,
    fillet: f64,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    use crate::body_ops::BodyOutcome;
    use crate::csg::{CsgOp, combine};
    use cw_math::eval::CurveEvaluator;
    let Some(id) = state.target_body else {
        return Ok(None);
    };
    let Some(source) = inputs.body(id) else {
        return Ok(None);
    };
    if !essentially_zero(fillet) {
        return Ok(None);
    }
    let bad = FeatureError::InternalValidation("the web cannot reach the target");
    if thickness <= 0. || depth.is_some_and(|d| d <= 0.) {
        return Err(bad);
    }
    let mut result = source.clone();
    let hits = |p, n, min| {
        crate::ray::ray_hits(source.topology(), p, n, min)
            .into_iter()
            .min_by(f64::total_cmp)
    };
    for chain in &state.chains {
        for (i, curve) in chain.iter().enumerate() {
            let Some(cw_geom::Curve3D::Line(line)) = comp.sketch_curve_geometry(*curve) else {
                return Ok(None);
            };
            let Some(normal) = comp
                .sketch_curve_normal(*curve)
                .and_then(|n| n.try_normalized())
            else {
                return Ok(None);
            };
            let Ok((Some(mut a), Some(mut b))) = line.end_points() else {
                return Ok(None);
            };
            let tangent = (b - a).try_normalized().ok_or(bad.clone())?;
            let along = if state.is_flipped { normal } else { -normal };
            let width = along.cross(tangent).try_normalized().ok_or(bad.clone())?;
            let mid = a + (b - a) * 0.5;
            let length = depth
                .or_else(|| hits(mid, along, 1e-7))
                .ok_or(bad.clone())?;
            if state.is_extended {
                if i == 0 {
                    a = a - tangent * hits(a, -tangent, -1e-7).unwrap_or(0.).max(0.);
                }
                if i + 1 == chain.len() {
                    b = b + tangent * hits(b, tangent, -1e-7).unwrap_or(0.).max(0.);
                }
            }
            let offset = if state.is_symmetric {
                0.
            } else if state.is_thickness_from_top {
                -0.5 * thickness
            } else {
                0.5 * thickness
            };
            let section = |d: f64| -> Result<Vec<_>, FeatureError> {
                let half = thickness * 0.5 + draft.tan() * d;
                if half <= 0. {
                    return Err(bad.clone());
                }
                let lo = along * d + width * (offset - half);
                let hi = along * d + width * (offset + half);
                Ok(vec![a + lo, b + lo, b + hi, a + hi])
            };
            let tool = crate::sections::polygon(&[section(0.)?, section(length)?], true, true)?;
            result = combine(&result, &tool, CsgOp::Union)?;
        }
    }
    Ok(Some(BodyOutcome {
        bodies: vec![(Some(id), result)],
        ..BodyOutcome::default()
    }))
}

pub(crate) fn recompute(comp: &mut Component, id: FeatureId) {
    crate::body_ops::recompute_with(comp, id, |comp, inputs| {
        let Some(state) = comp.web_state(id) else {
            return Ok(None);
        };
        if inputs.is_empty() {
            return Ok(None);
        }
        let read = |role: &str| {
            let pid = comp
                .feature(id)
                .and_then(|f| {
                    f.parameters()
                        .iter()
                        .find(|p| comp.param(**p).is_some_and(|v| v.role() == role))
                })
                .ok_or(FeatureError::EmptySlot)?;
            comp.params().value(*pid, comp.document_units())
        };
        let depth = (state.extent_type == RibWebExtentTypes::DistanceRibWebExtentType)
            .then(|| read(DEPTH_ROLE))
            .transpose()?;
        plan(
            comp,
            inputs,
            state,
            read(THICKNESS_ROLE)?,
            depth,
            read(DRAFT_ANGLE_ROLE)?,
            read(FILLET_RADIUS_ROLE)?,
        )
    });
}

fn allocate(
    comp: &mut Component,
    role: &'static str,
    units: &'static str,
    value: &ValueInput,
) -> ParamId {
    let id = comp.allocate_param_with_units(role, units);
    comp.write_value(id, value);
    id
}

// ---------------------------------------------------------------------------
// The feature view (§20)
// ---------------------------------------------------------------------------

/// The `WebFeature` readback surface (§20).
#[derive(Clone, Copy, Debug)]
pub struct WebFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> WebFeature<'a> {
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

    fn state(&self) -> Option<&'a WebState> {
        self.comp.web_state(self.feature)
    }

    fn param_by_role(&self, role: &str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        feature
            .parameters()
            .iter()
            .filter_map(|pid| self.comp.param(*pid))
            .find(|p| p.role() == role)
    }

    /// A parameter whose value is not essentially zero (|v| < 1e-8).
    fn nonzero_param(&self, role: &str) -> Option<&'a ModelParameter> {
        let param = self.param_by_role(role)?;
        let value = param.value(self.comp.document_units()).ok()?;
        (!essentially_zero(value)).then_some(param)
    }

    /// `thickness` (§20): the `Thickness` parameter.
    #[must_use]
    pub fn thickness(&self) -> Option<&'a ModelParameter> {
        self.param_by_role(THICKNESS_ROLE)
    }

    /// `depth` (§20): the `Depth` parameter; null when the feature has none.
    #[must_use]
    pub fn depth(&self) -> Option<&'a ModelParameter> {
        self.param_by_role(DEPTH_ROLE)
    }

    /// `draftAngle` (§20): the `DraftAngle` parameter; null when its value is
    /// below 1e-8 in magnitude.
    #[must_use]
    pub fn draft_angle(&self) -> Option<&'a ModelParameter> {
        self.nonzero_param(DRAFT_ANGLE_ROLE)
    }

    /// `filletRadius` (§20): the `FilletRadius` parameter; null when its value
    /// is below 1e-8 in magnitude.
    #[must_use]
    pub fn fillet_radius(&self) -> Option<&'a ModelParameter> {
        self.nonzero_param(FILLET_RADIUS_ROLE)
    }

    /// `curves` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn curves(&self) -> Option<&'a [SketchCurveId]> {
        self.state().map(WebState::curves)
    }

    /// The chains the curves were grouped into; null for a direct feature.
    #[must_use]
    pub fn chains(&self) -> Option<&'a [Vec<SketchCurveId>]> {
        self.state().map(WebState::chains)
    }

    /// `isSymmetric` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(WebState::is_symmetric)
    }

    /// `isThicknessFromTop` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_thickness_from_top(&self) -> Option<bool> {
        self.state().map(WebState::is_thickness_from_top)
    }

    /// `isExtended` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_extended(&self) -> Option<bool> {
        self.state().map(WebState::is_extended)
    }

    /// `isFlipped` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_flipped(&self) -> Option<bool> {
        self.state().map(WebState::is_flipped)
    }

    /// `extentType` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn extent_type(&self) -> Option<RibWebExtentTypes> {
        self.state().map(WebState::extent_type)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§20)
    // -----------------------------------------------------------------------

    /// `curves` (set [RB], §20): the curves are checked before the roll-back
    /// gate; the setter then re-runs the creation in edit mode, grouping the
    /// new curves into chains.
    ///
    /// # Errors
    /// Code 3 for a null or empty curve list, then for a feature that cannot
    /// be edited; code 2 when the curves make no chain.
    pub fn set_curves(
        comp: &mut Component,
        feature: FeatureId,
        curves: Option<Vec<SketchCurveId>>,
    ) -> Result<(), FeatureError> {
        let Some(curves) = curves else {
            return Err(FeatureError::NullArgument("curves"));
        };
        if curves.is_empty() {
            return Err(FeatureError::InvalidArgument("curves"));
        }
        comp.rollback_state(feature).check()?;
        let chains = chain_curves(comp, &curves)?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.curves = curves;
            s.chains = chains;
        }
        recompute(comp, feature);
        Ok(())
    }

    fn set_flag(
        comp: &mut Component,
        feature: FeatureId,
        set: impl FnOnce(&mut WebState),
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            set(s);
        }
        recompute(comp, feature);
        Ok(())
    }

    /// `isExtended` (set [RB], §20).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_extended(
        comp: &mut Component,
        feature: FeatureId,
        extended: bool,
    ) -> Result<(), FeatureError> {
        Self::set_flag(comp, feature, |s| s.is_extended = extended)
    }

    /// `isFlipped` (set [RB], §20).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_flipped(
        comp: &mut Component,
        feature: FeatureId,
        flipped: bool,
    ) -> Result<(), FeatureError> {
        Self::set_flag(comp, feature, |s| s.is_flipped = flipped)
    }

    /// `isSymmetric` (set [RB], §20).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        Self::set_flag(comp, feature, |s| s.is_symmetric = symmetric)
    }

    /// `isThicknessFromTop` (set [RB], §20).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_thickness_from_top(
        comp: &mut Component,
        feature: FeatureId,
        from_top: bool,
    ) -> Result<(), FeatureError> {
        Self::set_flag(comp, feature, |s| s.is_thickness_from_top = from_top)
    }

    /// `setDistanceExtent(distance)` (set [RB], §20): a null distance fails
    /// first, then the roll-back gate; the creation re-runs in edit mode with
    /// a distance extent, so the feature gets its `Depth` parameter.
    ///
    /// # Errors
    /// Code 3 for a null distance, then for a feature that cannot be edited.
    pub fn set_distance_extent(
        comp: &mut Component,
        feature: FeatureId,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        comp.rollback_state(feature).check()?;
        let existing = WebFeature::new(comp, feature).depth().is_some();
        if existing {
            let pid = comp
                .feature(feature)
                .and_then(|f| {
                    f.parameters()
                        .iter()
                        .copied()
                        .find(|p| comp.param(*p).is_some_and(|m| m.role() == DEPTH_ROLE))
                })
                .ok_or(FeatureError::InternalValidation(
                    "the depth parameter is gone",
                ))?;
            comp.write_value(pid, &distance);
        } else {
            let pid = allocate(comp, DEPTH_ROLE, "cm", &distance);
            if let Some(f) = comp.feature_mut(feature) {
                let at = 1.min(f.param_ids.len());
                f.param_ids.insert(at, pid);
            }
        }
        if let Some(s) = comp.web_state_mut(feature) {
            s.extent_type = RibWebExtentTypes::DistanceRibWebExtentType;
        }
        recompute(comp, feature);
        Ok(true)
    }

    /// `setToNextExtent()` (set [RB], §20): a feature already at ToNext
    /// returns true at once; otherwise the roll-back gate runs and the
    /// creation re-runs in edit mode with a ToNext extent, which has no
    /// `Depth` parameter.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_to_next_extent(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        if WebFeature::new(comp, feature).extent_type()
            == Some(RibWebExtentTypes::ToNextRibWebExtentType)
        {
            return Ok(true);
        }
        comp.rollback_state(feature).check()?;
        let depth = comp.feature(feature).and_then(|f| {
            f.parameters()
                .iter()
                .copied()
                .find(|p| comp.param(*p).is_some_and(|m| m.role() == DEPTH_ROLE))
        });
        if let Some(pid) = depth {
            if let Some(f) = comp.feature_mut(feature) {
                f.param_ids.retain(|p| *p != pid);
            }
            comp.remove_param(pid);
        }
        if let Some(s) = comp.web_state_mut(feature) {
            s.extent_type = RibWebExtentTypes::ToNextRibWebExtentType;
        }
        recompute(comp, feature);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use cw_math::Point3;

    /// An input over one registered line curve, thickness 0.5, on body 7.
    fn input(comp: &mut Component) -> WebFeatureInput {
        let a = comp.add_sketch_point(Point3::new(0.0, 0.0, 0.0));
        let b = comp.add_sketch_point(Point3::new(1.0, 0.0, 0.0));
        let line = comp.add_sketch_curve(cw_geom::Curve3D::Line(
            cw_geom::Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))
                .unwrap(),
        ));
        comp.set_sketch_curve_ends(line, a, b);
        WebFeatures::create_input(vec![line], ValueInput::Real(0.5), BodyId::new(7)).unwrap()
    }

    #[test]
    fn web_feature_class_surface() {
        assert_eq!(FeatureClass::Web.index(), 39);
        assert_eq!(FeatureClass::Web.class_type(), "cw::fusion::WebFeature");
        assert_eq!(FeatureClass::Web.default_name_key(), "FeatureWeb");
        assert!(FeatureClass::Web.is_proxyable());
    }

    #[test]
    fn web_input_defaults() {
        let input = WebFeatureInput::new();
        assert!(input.is_symmetric());
        assert!(!input.is_flipped());
        assert!(input.is_extended());
        assert!(!input.is_thickness_from_top());
        assert_eq!(
            input.extent_type(),
            RibWebExtentTypes::ToNextRibWebExtentType
        );
        assert!(input.thickness().is_none());
        assert!(input.target_body().is_none());
        assert!(input.curves().is_empty());
    }

    #[test]
    fn web_direct_feature_carries_no_state() {
        let mut comp = Component::new_direct();
        let input = input(&mut comp);
        add_web(&mut comp, &input).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert!(view.curves().is_none());
        assert!(view.extent_type().is_none());
        assert!(view.thickness().is_some());
    }

    #[test]
    fn web_gated_setters_need_rollback() {
        let mut comp = Component::new();
        let input = input(&mut comp);
        let curves = input.curves().to_vec();
        let id = add_web(&mut comp, &input).unwrap();
        for err in [
            WebFeature::set_curves(&mut comp, id, Some(curves.clone())).unwrap_err(),
            WebFeature::set_is_extended(&mut comp, id, false).unwrap_err(),
            WebFeature::set_is_flipped(&mut comp, id, true).unwrap_err(),
            WebFeature::set_is_symmetric(&mut comp, id, false).unwrap_err(),
            WebFeature::set_is_thickness_from_top(&mut comp, id, true).unwrap_err(),
        ] {
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        comp.roll_to(id).unwrap();
        WebFeature::set_curves(&mut comp, id, Some(curves.clone())).unwrap();
        WebFeature::set_is_flipped(&mut comp, id, true).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.curves(), Some(&curves[..]));
        assert_eq!(view.is_flipped(), Some(true));
        WebFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(3.0))).unwrap();
        assert!(WebFeatures::new(&comp).item(0).unwrap().depth().is_some());
        WebFeature::set_to_next_extent(&mut comp, id).unwrap();
        assert!(WebFeatures::new(&comp).item(0).unwrap().depth().is_none());
    }

    #[test]
    fn web_item_out_of_range() {
        let mut comp = Component::new();
        let input = input(&mut comp);
        add_web(&mut comp, &input).unwrap();
        let err = WebFeatures::new(&comp).item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(WebFeatures::new(&comp).item_by_name("Web9").is_none());
    }

    #[test]
    fn a_target_body_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut gone_input = input(&mut comp);
        gone_input.set_target_body(Some(gone)).unwrap();
        let err = add_web(&mut comp, &gone_input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(remove).unwrap();
        assert!(add_web(&mut comp, &gone_input).is_ok());
    }

    #[test]
    fn a_creation_occurrence_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let occurrence = comp.allocate_occurrence();
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut gone_input = input(&mut comp);
        gone_input.set_creation_occurrence(Some(occurrence));
        let err = add_web(&mut comp, &gone_input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(remove).unwrap();
        assert!(add_web(&mut comp, &gone_input).is_ok());
    }
}
