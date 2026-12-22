//! `scale.rs`: the scale family (M-Z §9.3).
//!
//! `ScaleFeatures` / `ScaleFeature` / `ScaleFeatureInput`. The settled
//! contracts:
//!
//! - `createInput(inputEntities, point, scaleFactor)` rejects a null
//!   argument with code 3, in argument order. The input it returns is
//!   uniform and carries the factor.
//! - Input `scaleFactor` (set): null → code 3, no range check (0 and negative
//!   factors are accepted here and rejected at `add`), and the input becomes
//!   uniform. `setToNonUniform(x, y, z)`: a null x, y or z → code 3 in that
//!   order; inputs that include a sketch or a component make it report
//!   failure (false); otherwise it stores the three axis factors, clears the
//!   uniform flag and keeps the previous scalar. `point` (set): null → code
//!   3.
//! - Every ValueInput getter of the input raises code 2 when its value was
//!   never set: a uniform input's `xScale` is an error, a fresh non-uniform
//!   input's `scaleFactor` still reads the `createInput` value.
//! - `add` returns null in a direct design, even when it succeeds. In a
//!   parametric design the feature allocates only the parameters its mode
//!   uses: `scaleFactor` for a uniform scale, `xScaleFactor`,
//!   `yScaleFactor`, `zScaleFactor` (in XYZ order) for a non-uniform one. A
//!   uniform factor of 0 or −1 fails `add` with code 3.
//! - Feature getters: `scaleFactor`, `xScale`, `yScale`, `zScale` read the
//!   parameter the stored feature holds in that slot and do not test
//!   `isUniform`; null without an error when the design is direct or the
//!   slot is empty. `isUniform` reads the stored mode flag (false for a
//!   direct design). `setToUniform(factor)`: null → code 3, then the
//!   roll-back gate (code 3). `setToNonUniform(x, y, z)`: x, y, z null checks
//!   in order (code 3), then the same gate. `inputEntities` and `point`
//!   setters need the roll-back too.
//! - Compute: no resolving point fails ("no reference point"); no input
//!   entity that resolves fails ("no target body"), both code 3 here. All four factors start at 1.0; a
//!   uniform scale reads only the single factor, a non-uniform one only x,
//!   y, z. The transform moves the point to the origin, applies the
//!   diagonal (uniform factor × x, y, z) and moves back. The body copies are
//!   transformed through the frozen `cw-brep` `transform` operation (which
//!   accepts scale matrices on transient bodies).
//! - Fixture (§22.1 items 14/44/45): the 4 × 4 × 2 box scaled uniformly by 2
//!   about the origin has volume 256 and only the scalar parameter;
//!   non-uniform (2, 3, 4) gives 768, a null scalar and three axis
//!   parameters in XYZ order. Uniform factors at or below 10⁻⁶ leave the
//!   box geometry unchanged with a healthy feature; 1.0001 × 10⁻⁶ already
//!   scales it (§22.1 item 14).

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_math::{Matrix4, Point3};
use cw_topology::{BodyId, VertexId};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::value_text;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::sketch_driven::SketchDrivenState;

/// The largest uniform factor that leaves the geometry unchanged (§22.1 item
/// 14: 10⁻⁶ left the box unchanged, 1.0001 × 10⁻⁶ scaled it). Whether the
/// threshold is absolute or relative to the body size is open (`UNCERTAIN.md`).
pub const UNCHANGED_SCALE_LIMIT: f64 = 1e-6;

// ---------------------------------------------------------------------------
// The entities (M-Z §9.3)
// ---------------------------------------------------------------------------

/// One entity a scale applies to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ScaleInputEntity {
    /// A sketch (raw handle).
    Sketch(u64),
    /// A BRep body.
    Body(BodyId),
    /// A T-Spline body (raw handle).
    TSplineBody(u64),
    /// A mesh body (raw handle): direct designs only.
    MeshBody(u64),
    /// The root component: direct designs only.
    RootComponent,
    /// An occurrence: direct designs only.
    Occurrence(OccurrenceId),
}

impl ScaleInputEntity {
    /// Whether a non-uniform scale refuses this entity (sketches and
    /// components, §9.3).
    #[must_use]
    pub const fn blocks_non_uniform(self) -> bool {
        matches!(
            self,
            Self::Sketch(_) | Self::RootComponent | Self::Occurrence(_)
        )
    }

    /// Whether a parametric design accepts this entity (sketches, BRep bodies
    /// and T-Spline bodies, §9.3).
    #[must_use]
    pub const fn parametric_allowed(self) -> bool {
        matches!(self, Self::Sketch(_) | Self::Body(_) | Self::TSplineBody(_))
    }
}

/// The fixed point of the scale (§9.3): a BRep vertex, a sketch point or a
/// construction point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScalePoint {
    /// A vertex of a registered body.
    BRepVertex {
        /// The owning body.
        body: BodyId,
        /// The vertex.
        vertex: VertexId,
    },
    /// A sketch point (raw handle) and its model-space position.
    SketchPoint {
        /// The handle.
        id: u64,
        /// The position (cm).
        position: Point3,
    },
    /// A construction point (raw handle) and its position.
    ConstructionPoint {
        /// The handle.
        id: u64,
        /// The position (cm).
        position: Point3,
    },
}

impl ScalePoint {
    /// The position of the point, when it resolves.
    #[must_use]
    pub fn position(&self, comp: &Component) -> Option<Point3> {
        match *self {
            Self::BRepVertex { body, vertex } => {
                Some(comp.body_geometry(body)?.vertex(vertex)?.point)
            }
            Self::SketchPoint { position, .. } | Self::ConstructionPoint { position, .. } => {
                Some(position)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The input (M-Z §9.3)
// ---------------------------------------------------------------------------

/// The `ScaleFeatureInput` request object. Built by
/// [`ScaleFeatures::create_input`].
#[derive(Clone, Debug)]
pub struct ScaleFeatureInput {
    input_entities: Vec<ScaleInputEntity>,
    point: ScalePoint,
    scale_factor: Option<ValueInput>,
    axis_factors: Option<[ValueInput; 3]>,
    is_uniform: bool,
    target_base_feature: Option<FeatureId>,
}

/// The code-2 failure of an input getter whose value was never set.
const fn unset(member: &'static str) -> FeatureError {
    FeatureError::InternalValidation(member)
}

impl ScaleFeatureInput {
    /// `inputEntities` (get).
    #[must_use]
    pub fn input_entities(&self) -> &[ScaleInputEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null collection.
    pub fn set_input_entities(
        &mut self,
        entities: Option<Vec<ScaleInputEntity>>,
    ) -> Result<(), FeatureError> {
        self.input_entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        Ok(())
    }

    /// `point` (get).
    #[must_use]
    pub const fn point(&self) -> ScalePoint {
        self.point
    }

    /// `point` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null point.
    pub fn set_point(&mut self, point: Option<ScalePoint>) -> Result<(), FeatureError> {
        self.point = point.ok_or(FeatureError::NullArgument("point"))?;
        Ok(())
    }

    /// `scaleFactor` (get): code 2 when never set.
    ///
    /// # Errors
    /// Code 2 when the factor was never set.
    pub fn scale_factor(&self) -> Result<&ValueInput, FeatureError> {
        self.scale_factor
            .as_ref()
            .ok_or(unset("the scale factor was never set"))
    }

    /// `scaleFactor` (set): null → code 3; no range check; the input becomes
    /// uniform.
    ///
    /// # Errors
    /// Code 3 for a null factor.
    pub fn set_scale_factor(&mut self, factor: Option<ValueInput>) -> Result<(), FeatureError> {
        self.scale_factor = Some(factor.ok_or(FeatureError::NullArgument("scaleFactor"))?);
        self.is_uniform = true;
        Ok(())
    }

    /// `isUniform` (read-only): true after `createInput`.
    #[must_use]
    pub const fn is_uniform(&self) -> bool {
        self.is_uniform
    }

    /// `setToNonUniform(x, y, z)`: null x, y, z → code 3 in that order; an
    /// input that includes a sketch or a component reports false; otherwise
    /// the axis factors are stored, the uniform flag cleared and the scalar
    /// kept.
    ///
    /// # Errors
    /// Code 3 for a null axis factor.
    pub fn set_to_non_uniform(
        &mut self,
        x: Option<ValueInput>,
        y: Option<ValueInput>,
        z: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let x = x.ok_or(FeatureError::NullArgument("xScale"))?;
        let y = y.ok_or(FeatureError::NullArgument("yScale"))?;
        let z = z.ok_or(FeatureError::NullArgument("zScale"))?;
        if self.input_entities.iter().any(|e| e.blocks_non_uniform()) {
            return Ok(false);
        }
        self.axis_factors = Some([x, y, z]);
        self.is_uniform = false;
        Ok(true)
    }

    fn axis(&self, i: usize, member: &'static str) -> Result<&ValueInput, FeatureError> {
        self.axis_factors
            .as_ref()
            .map(|a| &a[i])
            .ok_or(unset(member))
    }

    /// `xScale` (read-only): code 2 when never set.
    ///
    /// # Errors
    /// Code 2 when the axis factors were never set.
    pub fn x_scale(&self) -> Result<&ValueInput, FeatureError> {
        self.axis(0, "the x scale was never set")
    }

    /// `yScale` (read-only): code 2 when never set.
    ///
    /// # Errors
    /// Code 2 when the axis factors were never set.
    pub fn y_scale(&self) -> Result<&ValueInput, FeatureError> {
        self.axis(1, "the y scale was never set")
    }

    /// `zScale` (read-only): code 2 when never set.
    ///
    /// # Errors
    /// Code 2 when the axis factors were never set.
    pub fn z_scale(&self) -> Result<&ValueInput, FeatureError> {
        self.axis(2, "the z scale was never set")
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
}

// ---------------------------------------------------------------------------
// The stored state
// ---------------------------------------------------------------------------

/// The stored state of a parametric scale feature: the entities, the point,
/// the mode flag and the four parameter slots (`scaleFactor`,
/// `xScaleFactor`, `yScaleFactor`, `zScaleFactor`).
#[derive(Clone, Debug)]
pub struct ScaleState {
    input_entities: Vec<ScaleInputEntity>,
    point: ScalePoint,
    is_uniform: bool,
    scale_factor: Option<ParamId>,
    axis_factors: Option<[ParamId; 3]>,
}

impl ScaleState {
    /// The input entities.
    #[must_use]
    pub fn input_entities(&self) -> &[ScaleInputEntity] {
        &self.input_entities
    }

    /// The fixed point.
    #[must_use]
    pub const fn point(&self) -> ScalePoint {
        self.point
    }

    /// The stored mode flag.
    #[must_use]
    pub const fn is_uniform(&self) -> bool {
        self.is_uniform
    }
}

impl Component {
    /// The stored state of a live parametric scale feature.
    #[must_use]
    pub fn scale_state(&self, id: FeatureId) -> Option<&ScaleState> {
        match self.sketch_driven_state(id)? {
            SketchDrivenState::Scale(state) => Some(state),
            _ => None,
        }
    }

    fn scale_state_mut(&mut self, id: FeatureId) -> Option<&mut ScaleState> {
        match self.sketch_driven_state_mut(id)? {
            SketchDrivenState::Scale(state) => Some(state),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The collection (M-Z §9.3)
// ---------------------------------------------------------------------------

/// The `ScaleFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct ScaleFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ScaleFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Scale)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<ScaleFeature<'a>, FeatureError> {
        let &id = self.live_ids().get(index).ok_or(FeatureError::BadIndex)?;
        Ok(ScaleFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: null without an error when nothing matches.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ScaleFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ScaleFeature::new(self.comp, id))
    }

    /// `createInput(inputEntities, point, scaleFactor)`: null → code 3 in
    /// argument order. The input is uniform with the factor set; no range
    /// check (§22.1 item 50: −1 and 0 are accepted here).
    ///
    /// # Errors
    /// Code 3 for a null argument.
    pub fn create_input(
        entities: Option<Vec<ScaleInputEntity>>,
        point: Option<ScalePoint>,
        scale_factor: Option<ValueInput>,
    ) -> Result<ScaleFeatureInput, FeatureError> {
        let entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        let point = point.ok_or(FeatureError::NullArgument("point"))?;
        let factor = scale_factor.ok_or(FeatureError::NullArgument("scaleFactor"))?;
        Ok(ScaleFeatureInput {
            input_entities: entities,
            point,
            scale_factor: Some(factor),
            axis_factors: None,
            is_uniform: true,
            target_base_feature: None,
        })
    }
}

/// `ScaleFeatures.createInput` with the failure recorded in the last-error
/// sink.
///
/// # Errors
/// As [`ScaleFeatures::create_input`].
pub fn create_scale_input(
    entities: Option<Vec<ScaleInputEntity>>,
    point: Option<ScalePoint>,
    scale_factor: Option<ValueInput>,
) -> Result<ScaleFeatureInput, FeatureError> {
    ScaleFeatures::create_input(entities, point, scale_factor).inspect_err(record_feature_error)
}

// ---------------------------------------------------------------------------
// The add path
// ---------------------------------------------------------------------------

const UNIFORM_ROLES: [&str; 1] = ["scaleFactor"];
const AXIS_ROLES: [&str; 3] = ["xScaleFactor", "yScaleFactor", "zScaleFactor"];

/// Evaluates a ValueInput factor (unitless) without allocating a parameter.
fn factor_value(comp: &Component, value: &ValueInput) -> Result<f64, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp.params().evaluate(text, "", &context),
    }
}

/// The add-time checks: entities allowed for the design kind, a resolving
/// point, and positive factors.
fn check_scale_input(comp: &Component, input: &ScaleFeatureInput) -> Result<(), FeatureError> {
    let bodies: Vec<BodyId> = input
        .input_entities
        .iter()
        .filter_map(|e| match e {
            ScaleInputEntity::Body(b) => Some(*b),
            _ => None,
        })
        .collect();
    comp.check_body_inputs(&bodies)?;
    let occurrences: Vec<OccurrenceId> = input
        .input_entities
        .iter()
        .filter_map(|e| match e {
            ScaleInputEntity::Occurrence(o) => Some(*o),
            _ => None,
        })
        .collect();
    comp.check_occurrence_inputs(&occurrences)?;
    if comp.is_parametric_component()
        && input.input_entities.iter().any(|e| !e.parametric_allowed())
    {
        return Err(FeatureError::InvalidArgument("inputEntities"));
    }
    if input.point.position(comp).is_none() {
        return Err(FeatureError::InvalidArgument("point"));
    }
    if input.is_uniform {
        let factor = input
            .scale_factor
            .as_ref()
            .ok_or(FeatureError::InvalidArgument("scaleFactor"))?;
        if factor_value(comp, factor)? <= 0.0 {
            return Err(FeatureError::RequestFailed(
                "a scale needs a positive factor",
            ));
        }
    } else {
        let axes = input
            .axis_factors
            .as_ref()
            .ok_or(FeatureError::InvalidArgument("xScale"))?;
        for axis in axes {
            if factor_value(comp, axis)? <= 0.0 {
                return Err(FeatureError::RequestFailed(
                    "a scale needs positive axis factors",
                ));
            }
        }
    }
    Ok(())
}

/// `ScaleFeatures.add(input)` (§9.3): creates the feature. A direct design
/// returns `Ok(None)` even when the scale succeeds; failures are recorded
/// in the last-error sink.
///
/// # Errors
/// Code 3 for a removed body or occurrence, an entity the design kind does
/// not accept, a point that does not resolve, or a factor at or below zero.
pub fn add_scale(
    comp: &mut Component,
    input: &ScaleFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    create_scale(comp, input).inspect_err(record_feature_error)
}

fn create_scale(
    comp: &mut Component,
    input: &ScaleFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    check_scale_input(comp, input)?;
    if !comp.is_parametric_component() {
        comp.add_feature_without_timeline(FeatureClass::Scale, &[]);
        return Ok(None);
    }
    let (roles, values): (&[&'static str], Vec<&ValueInput>) = if input.is_uniform {
        (
            &UNIFORM_ROLES,
            input.scale_factor.iter().collect::<Vec<_>>(),
        )
    } else {
        (
            &AXIS_ROLES,
            input
                .axis_factors
                .as_ref()
                .map(|a| a.iter().collect())
                .unwrap_or_default(),
        )
    };
    let id = comp.add_feature_with_roles(FeatureClass::Scale, roles);
    let params: Vec<ParamId> = comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
        FeatureError::InternalValidation("the fresh scale feature is not live"),
    )?;
    for (pid, value) in params.iter().zip(values) {
        if let Some(param) = comp.param_mut(*pid) {
            param.set_expression(&value_text(value));
        }
    }
    let (scale_factor, axis_factors) = if input.is_uniform {
        (params.first().copied(), None)
    } else {
        (None, Some([params[0], params[1], params[2]]))
    };
    comp.set_sketch_driven_state(
        id,
        SketchDrivenState::Scale(ScaleState {
            input_entities: input.input_entities.clone(),
            point: input.point,
            is_uniform: input.is_uniform,
            scale_factor,
            axis_factors,
        }),
    );
    Ok(Some(id))
}

// ---------------------------------------------------------------------------
// The feature (M-Z §9.3)
// ---------------------------------------------------------------------------

/// The `ScaleFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct ScaleFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ScaleFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a ScaleState> {
        self.comp.scale_state(self.feature)
    }

    /// `inputEntities` (get): empty for a direct feature.
    #[must_use]
    pub fn input_entities(&self) -> &'a [ScaleInputEntity] {
        self.state().map_or(&[], |s| s.input_entities.as_slice())
    }

    /// `point` (get): null for a direct feature.
    #[must_use]
    pub fn point(&self) -> Option<ScalePoint> {
        self.state().map(|s| s.point)
    }

    /// `isUniform`: the stored mode flag; false for a direct feature.
    #[must_use]
    pub fn is_uniform(&self) -> bool {
        self.state().is_some_and(|s| s.is_uniform)
    }

    /// `scaleFactor`: the parameter in the scalar slot; null when the slot is
    /// empty or the feature is direct. Does not test `isUniform`.
    #[must_use]
    pub fn scale_factor(&self) -> Option<&'a ModelParameter> {
        self.comp.param(self.state()?.scale_factor?)
    }

    fn axis(&self, i: usize) -> Option<&'a ModelParameter> {
        self.comp.param(self.state()?.axis_factors?[i])
    }

    /// `xScale`: the parameter in the x slot; null when empty or direct.
    #[must_use]
    pub fn x_scale(&self) -> Option<&'a ModelParameter> {
        self.axis(0)
    }

    /// `yScale`: the parameter in the y slot; null when empty or direct.
    #[must_use]
    pub fn y_scale(&self) -> Option<&'a ModelParameter> {
        self.axis(1)
    }

    /// `zScale`: the parameter in the z slot; null when empty or direct.
    #[must_use]
    pub fn z_scale(&self) -> Option<&'a ModelParameter> {
        self.axis(2)
    }

    /// `inputEntities` (set, gated): null → code 3, then the roll-back gate.
    /// A non-uniform feature refuses sketches and components (false).
    ///
    /// # Errors
    /// Code 3 for a null collection, a feature that cannot be edited, or a
    /// removed body or occurrence.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Option<Vec<ScaleInputEntity>>,
    ) -> Result<bool, FeatureError> {
        let entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.scale_state(feature) else {
            return Ok(false);
        };
        if !state.is_uniform && entities.iter().any(|e| e.blocks_non_uniform()) {
            return Ok(false);
        }
        if entities.iter().any(|e| !e.parametric_allowed()) {
            return Err(FeatureError::InvalidArgument("inputEntities"));
        }
        if let Some(state) = comp.scale_state_mut(feature) {
            state.input_entities = entities;
        }
        Ok(true)
    }

    /// `point` (set, gated): null → code 3, then the roll-back gate.
    ///
    /// # Errors
    /// Code 3 for a null point, a feature that cannot be edited, or a point
    /// that does not resolve.
    pub fn set_point(
        comp: &mut Component,
        feature: FeatureId,
        point: Option<ScalePoint>,
    ) -> Result<(), FeatureError> {
        let point = point.ok_or(FeatureError::NullArgument("point"))?;
        comp.rollback_state(feature).check()?;
        if point.position(comp).is_none() {
            return Err(FeatureError::InvalidArgument("point"));
        }
        if let Some(state) = comp.scale_state_mut(feature) {
            state.point = point;
        }
        Ok(())
    }

    /// `setToUniform(scaleFactor)`: null → code 3, then the roll-back gate;
    /// the feature switches to uniform mode with one `scaleFactor`
    /// parameter (the axis parameters are freed). A factor at or below zero
    /// fails with code 2 and changes nothing.
    ///
    /// # Errors
    /// Code 3 for a null factor or a feature that cannot be edited; code 2
    /// for a failed edit.
    pub fn set_to_uniform(
        comp: &mut Component,
        feature: FeatureId,
        factor: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let factor = factor.ok_or(FeatureError::NullArgument("scaleFactor"))?;
        comp.rollback_state(feature).check()?;
        if comp.scale_state(feature).is_none() || factor_value(comp, &factor)? <= 0.0 {
            return Err(FeatureError::InternalValidation(
                "the uniform scale edit failed",
            ));
        }
        let old_axes = comp.scale_state(feature).and_then(|s| s.axis_factors);
        let old_scalar = comp.scale_state(feature).and_then(|s| s.scale_factor);
        let scalar = match old_scalar {
            Some(pid) => pid,
            None => comp.allocate_param(UNIFORM_ROLES[0], "1"),
        };
        if let Some(param) = comp.param_mut(scalar) {
            param.set_expression(&value_text(&factor));
        }
        for pid in old_axes.into_iter().flatten() {
            comp.remove_param(pid);
        }
        if let Some(state) = comp.scale_state_mut(feature) {
            state.is_uniform = true;
            state.scale_factor = Some(scalar);
            state.axis_factors = None;
        }
        Ok(true)
    }

    /// `setToNonUniform(x, y, z)`: x, y, z null checks in order (code 3),
    /// then the roll-back gate; inputs with a sketch or a component report
    /// false; otherwise the feature switches to non-uniform mode with the
    /// three axis parameters (the scalar is freed). A factor at or below
    /// zero fails with code 2 and changes nothing.
    ///
    /// # Errors
    /// Code 3 for a null factor or a feature that cannot be edited; code 2
    /// for a failed edit.
    pub fn set_to_non_uniform(
        comp: &mut Component,
        feature: FeatureId,
        x: Option<ValueInput>,
        y: Option<ValueInput>,
        z: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let x = x.ok_or(FeatureError::NullArgument("xScale"))?;
        let y = y.ok_or(FeatureError::NullArgument("yScale"))?;
        let z = z.ok_or(FeatureError::NullArgument("zScale"))?;
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.scale_state(feature) else {
            return Err(FeatureError::InternalValidation(
                "the non-uniform scale edit failed",
            ));
        };
        if state.input_entities.iter().any(|e| e.blocks_non_uniform()) {
            return Ok(false);
        }
        for v in [&x, &y, &z] {
            if factor_value(comp, v)? <= 0.0 {
                return Err(FeatureError::InternalValidation(
                    "the non-uniform scale edit failed",
                ));
            }
        }
        let old_scalar = state.scale_factor;
        let axes = match state.axis_factors {
            Some(axes) => axes,
            None => [
                comp.allocate_param(AXIS_ROLES[0], "1"),
                comp.allocate_param(AXIS_ROLES[1], "1"),
                comp.allocate_param(AXIS_ROLES[2], "1"),
            ],
        };
        for (pid, value) in axes.iter().zip([&x, &y, &z]) {
            if let Some(param) = comp.param_mut(*pid) {
                param.set_expression(&value_text(value));
            }
        }
        if let Some(pid) = old_scalar {
            comp.remove_param(pid);
        }
        if let Some(state) = comp.scale_state_mut(feature) {
            state.is_uniform = false;
            state.scale_factor = None;
            state.axis_factors = Some(axes);
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// The scale transform (§9.3): the point moves to the origin, the diagonal
/// (uniform factor × x, y, z) applies, and the point moves back.
#[must_use]
pub fn scale_transform(point: Point3, uniform: f64, axes: [f64; 3]) -> Matrix4 {
    let [x, y, z] = axes;
    let (sx, sy, sz) = (uniform * x, uniform * y, uniform * z);
    let to_origin = Matrix4::from_translation(-point.as_vector());
    let back = Matrix4::from_translation(point.as_vector());
    let diagonal = Matrix4::from_rows([
        [sx, 0.0, 0.0, 0.0],
        [0.0, sy, 0.0, 0.0],
        [0.0, 0.0, sz, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    let mut m = to_origin;
    m.transform_by(&diagonal);
    m.transform_by(&back);
    m
}

/// One scaled body.
#[derive(Clone, Debug)]
pub struct ScaledBody {
    /// The input body.
    pub body: BodyId,
    /// The scaled copy.
    pub geometry: BRepBody,
    /// Its volume (cm³), when the body is a planar solid.
    pub volume: Option<f64>,
}

/// The computed scale.
#[derive(Clone, Debug)]
pub struct ScaleComputed {
    /// The applied transform.
    pub transform: Matrix4,
    /// The scaled copies of the input bodies that carry geometry.
    pub bodies: Vec<ScaledBody>,
}

/// Computes a parametric scale feature: every input body with geometry is
/// copied and transformed.
///
/// # Errors
/// Code 3 ("no reference point") when the point does not resolve, code 3
/// ("no target body") when no input entity resolves; code 6 when a factor does
/// not evaluate; code 2 when the transform fails.
pub fn compute_scale(comp: &Component, feature: FeatureId) -> Result<ScaleComputed, FeatureError> {
    let state = comp
        .scale_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the scale feature has no stored state",
        ))?;
    let point = state
        .point
        .position(comp)
        .ok_or(FeatureError::RequestFailed(
            "the scale has no reference point",
        ))?;
    let resolving: Vec<BodyId> = state
        .input_entities
        .iter()
        .filter_map(|e| match e {
            ScaleInputEntity::Body(b) => comp.resolve_body(*b),
            _ => None,
        })
        .collect();
    let others = state.input_entities.iter().any(|e| {
        matches!(
            e,
            ScaleInputEntity::Sketch(_) | ScaleInputEntity::TSplineBody(_)
        )
    });
    if resolving.is_empty() && !others {
        return Err(FeatureError::RequestFailed("the scale has no target body"));
    }
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    // All four factors start at 1.0; each mode reads only its own.
    let mut uniform = 1.0;
    let mut axes = [1.0; 3];
    if state.is_uniform {
        if let Some(pid) = state.scale_factor {
            uniform = comp.params().value(pid, &context)?;
        }
    } else if let Some(pids) = state.axis_factors {
        for (slot, pid) in axes.iter_mut().zip(pids) {
            *slot = comp.params().value(pid, &context)?;
        }
    }
    let transform = if state.is_uniform && uniform <= UNCHANGED_SCALE_LIMIT {
        Matrix4::IDENTITY
    } else {
        scale_transform(point, uniform, axes)
    };
    let mut bodies = Vec::with_capacity(resolving.len());
    for body in resolving {
        let Some(geometry) = comp.body_geometry(body) else {
            continue;
        };
        let mut copy = geometry.clone();
        copy.set_is_transient(true);
        TemporaryBRepManager::get()
            .transform(Some(&mut copy), Some(transform))
            .map_err(|_| FeatureError::InternalValidation("the scale transform failed"))?;
        let volume = crate::polyhedral::signed_volume(copy.topology()).ok();
        bodies.push(ScaledBody {
            body,
            geometry: copy,
            volume,
        });
    }
    Ok(ScaleComputed { transform, bodies })
}

/// The unit vector helper the tests use to build oriented boxes.
#[cfg(test)]
fn axis(x: f64, y: f64, z: f64) -> cw_math::Vector3 {
    cw_math::Vector3::new(x, y, z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use cw_brep::OrientedBoundingBox3D;

    /// The 4 × 4 × 2 box [−2,2] × [−2,2] × [0,2] (volume 32) as body 7.
    fn box_body(comp: &mut Component) -> BodyId {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            axis(1.0, 0.0, 0.0),
            axis(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let id = BodyId::new(7);
        comp.register_body_geometry(id, body);
        id
    }

    fn origin() -> ScalePoint {
        ScalePoint::ConstructionPoint {
            id: 1,
            position: Point3::new(0.0, 0.0, 0.0),
        }
    }

    fn uniform(comp: &mut Component, factor: f64) -> Result<Option<FeatureId>, FeatureError> {
        let body = box_body(comp);
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(body)]),
            Some(origin()),
            Some(ValueInput::Real(factor)),
        )
        .unwrap();
        add_scale(comp, &input)
    }

    fn volume(comp: &Component, id: FeatureId) -> f64 {
        compute_scale(comp, id).unwrap().bodies[0].volume.unwrap()
    }

    #[test]
    fn create_input_checks_nulls_in_order_and_is_uniform() {
        let p = Some(origin());
        let f = Some(ValueInput::Real(2.0));
        assert!(matches!(
            ScaleFeatures::create_input(None, None, None),
            Err(FeatureError::NullArgument("inputEntities"))
        ));
        assert!(matches!(
            ScaleFeatures::create_input(Some(vec![]), None, None),
            Err(FeatureError::NullArgument("point"))
        ));
        assert!(matches!(
            ScaleFeatures::create_input(Some(vec![]), p, None),
            Err(FeatureError::NullArgument("scaleFactor"))
        ));
        let input = ScaleFeatures::create_input(Some(vec![]), p, f).unwrap();
        assert!(input.is_uniform());
        assert_eq!(input.scale_factor().unwrap(), &ValueInput::Real(2.0));
        assert_eq!(
            input.x_scale().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        clear_last_error();
        create_scale_input(None, p, None).unwrap_err();
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn input_construction_accepts_zero_and_negative_factors() {
        for factor in [0.0, -1.0] {
            let input = ScaleFeatures::create_input(
                Some(vec![]),
                Some(origin()),
                Some(ValueInput::Real(factor)),
            )
            .unwrap();
            assert_eq!(input.scale_factor().unwrap(), &ValueInput::Real(factor));
        }
    }

    #[test]
    fn non_uniform_input_keeps_the_scalar_and_refuses_sketches() {
        let mut input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(BodyId::new(1))]),
            Some(origin()),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        let r = |v| Some(ValueInput::Real(v));
        assert!(matches!(
            input.set_to_non_uniform(None, None, None),
            Err(FeatureError::NullArgument("xScale"))
        ));
        assert!(matches!(
            input.set_to_non_uniform(r(1.0), None, None),
            Err(FeatureError::NullArgument("yScale"))
        ));
        assert!(matches!(
            input.set_to_non_uniform(r(1.0), r(1.0), None),
            Err(FeatureError::NullArgument("zScale"))
        ));
        assert!(input.set_to_non_uniform(r(2.0), r(3.0), r(4.0)).unwrap());
        assert!(!input.is_uniform());
        assert_eq!(input.scale_factor().unwrap(), &ValueInput::Real(2.0));
        assert_eq!(input.z_scale().unwrap(), &ValueInput::Real(4.0));
        input.set_scale_factor(r(5.0)).unwrap();
        assert!(input.is_uniform());
        assert!(matches!(
            input.set_scale_factor(None),
            Err(FeatureError::NullArgument("scaleFactor"))
        ));
        assert!(matches!(
            input.set_point(None),
            Err(FeatureError::NullArgument("point"))
        ));
        for blocked in [ScaleInputEntity::Sketch(3), ScaleInputEntity::RootComponent] {
            input.set_input_entities(Some(vec![blocked])).unwrap();
            assert!(!input.set_to_non_uniform(r(2.0), r(3.0), r(4.0)).unwrap());
        }
    }

    #[test]
    fn uniform_two_about_the_origin_gives_256() {
        let mut comp = Component::new();
        let id = uniform(&mut comp, 2.0).unwrap().unwrap();
        assert!((volume(&comp, id) - 256.0).abs() < 1e-9);
        let view = ScaleFeatures::new(&comp).item(0).unwrap();
        assert!(view.is_uniform());
        assert_eq!(view.scale_factor().unwrap().role(), "scaleFactor");
        assert_eq!(view.scale_factor().unwrap().expression(), "2");
        assert!(view.x_scale().is_none());
        assert!(view.y_scale().is_none());
        assert!(view.z_scale().is_none());
        assert_eq!(comp.feature(id).unwrap().name(), "Scale1");
    }

    #[test]
    fn non_uniform_two_three_four_gives_768_with_axis_parameters_in_order() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let mut input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(body)]),
            Some(origin()),
            Some(ValueInput::Real(1.0)),
        )
        .unwrap();
        let r = |v| Some(ValueInput::Real(v));
        assert!(input.set_to_non_uniform(r(2.0), r(3.0), r(4.0)).unwrap());
        let id = add_scale(&mut comp, &input).unwrap().unwrap();
        assert!((volume(&comp, id) - 768.0).abs() < 1e-9);
        let view = ScaleFeature::new(&comp, id);
        assert!(!view.is_uniform());
        assert!(view.scale_factor().is_none());
        let names: Vec<&str> = [view.x_scale(), view.y_scale(), view.z_scale()]
            .into_iter()
            .map(|p| p.unwrap().name())
            .collect();
        assert_eq!(names, ["d1", "d2", "d3"]);
        assert_eq!(view.x_scale().unwrap().role(), "xScaleFactor");
        assert_eq!(view.z_scale().unwrap().expression(), "4");
    }

    #[test]
    fn uniform_zero_and_minus_one_fail_add_with_code_3() {
        for factor in [0.0, -1.0] {
            let mut comp = Component::new();
            clear_last_error();
            let err = uniform(&mut comp, factor).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(ScaleFeatures::new(&comp).count(), 0);
        }
    }

    #[test]
    fn tiny_factors_are_healthy_and_the_threshold_brackets_unchanged_geometry() {
        // §22.1 items 14/50: 1, 10⁻⁴ and 10⁻⁹ are healthy; the geometry is
        // unchanged at 10⁻⁶ and scaled at 1.0001 × 10⁻⁶.
        for (factor, expected) in [
            (1.0, 32.0),
            (1e-4, 32.0 * 1e-12),
            (1e-9, 32.0),
            (1e-6, 32.0),
            (1.0001e-6, 32.0 * 1.0001e-6_f64.powi(3)),
            (1.5, 32.0 * 1.5_f64.powi(3)),
        ] {
            let mut comp = Component::new();
            let id = uniform(&mut comp, factor).unwrap().unwrap();
            let v = volume(&comp, id);
            assert!(
                ((v - expected) / expected).abs() < 1e-9,
                "factor {factor}: {v} vs {expected}"
            );
        }
    }

    #[test]
    fn the_point_is_the_fixed_point() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let corner = ScalePoint::SketchPoint {
            id: 9,
            position: Point3::new(2.0, 2.0, 2.0),
        };
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(body)]),
            Some(corner),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        let id = add_scale(&mut comp, &input).unwrap().unwrap();
        let computed = compute_scale(&comp, id).unwrap();
        let topo = computed.bodies[0].geometry.topology();
        let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
        let min = points.iter().fold(f64::MAX, |m, p| m.min(p.x));
        let max = points.iter().fold(f64::MIN, |m, p| m.max(p.x));
        assert!((min + 6.0).abs() < 1e-12 && (max - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_vertex_point_resolves_through_the_body() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let vertex = comp.body_geometry(body).unwrap().vertices()[0];
        let at = comp
            .body_geometry(body)
            .unwrap()
            .vertex(vertex)
            .unwrap()
            .point;
        let point = ScalePoint::BRepVertex { body, vertex };
        assert_eq!(point.position(&comp), Some(at));
        let missing = ScalePoint::BRepVertex {
            body: BodyId::new(99),
            vertex,
        };
        assert_eq!(missing.position(&comp), None);
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(body)]),
            Some(missing),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        assert_eq!(
            add_scale(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn direct_designs_return_null_and_store_nothing() {
        let mut comp = Component::new_direct();
        assert_eq!(uniform(&mut comp, 2.0).unwrap(), None);
        assert_eq!(ScaleFeatures::new(&comp).count(), 1);
        let view = ScaleFeatures::new(&comp).item(0).unwrap();
        assert!(!view.is_uniform());
        assert!(view.scale_factor().is_none());
        assert!(view.point().is_none());
        assert!(view.input_entities().is_empty());
    }

    #[test]
    fn parametric_designs_refuse_meshes_and_components() {
        let mut comp = Component::new();
        for entity in [
            ScaleInputEntity::MeshBody(1),
            ScaleInputEntity::RootComponent,
        ] {
            let input = ScaleFeatures::create_input(
                Some(vec![entity]),
                Some(origin()),
                Some(ValueInput::Real(2.0)),
            )
            .unwrap();
            assert_eq!(
                add_scale(&mut comp, &input).unwrap_err().code(),
                FeatureErrorCode::BadApiCallError
            );
        }
        let mut direct = Component::new_direct();
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::RootComponent]),
            Some(origin()),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        assert_eq!(add_scale(&mut direct, &input).unwrap(), None);
    }

    #[test]
    fn no_resolving_target_is_no_target_body() {
        let mut comp = Component::new();
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(BodyId::new(55))]),
            Some(origin()),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        let id = add_scale(&mut comp, &input).unwrap().unwrap();
        assert!(matches!(
            compute_scale(&comp, id),
            Err(FeatureError::RequestFailed("the scale has no target body"))
        ));
    }

    #[test]
    fn the_mode_setters_swap_the_parameter_slots_behind_the_gate() {
        let mut comp = Component::new();
        let id = uniform(&mut comp, 2.0).unwrap().unwrap();
        let r = |v| Some(ValueInput::Real(v));
        // Null checks run before the gate, in x, y, z order.
        assert!(matches!(
            ScaleFeature::set_to_uniform(&mut comp, id, None),
            Err(FeatureError::NullArgument("scaleFactor"))
        ));
        assert!(matches!(
            ScaleFeature::set_to_non_uniform(&mut comp, id, r(1.0), None, r(1.0)),
            Err(FeatureError::NullArgument("yScale"))
        ));
        let gate = FeatureErrorCode::BadApiCallError;
        assert_eq!(
            ScaleFeature::set_to_uniform(&mut comp, id, r(3.0))
                .unwrap_err()
                .code(),
            gate
        );
        assert_eq!(
            ScaleFeature::set_point(&mut comp, id, Some(origin()))
                .unwrap_err()
                .code(),
            gate
        );
        comp.roll_to(id).unwrap();
        assert!(ScaleFeature::set_to_non_uniform(&mut comp, id, r(2.0), r(3.0), r(4.0)).unwrap());
        let view = ScaleFeature::new(&comp, id);
        assert!(!view.is_uniform());
        assert!(view.scale_factor().is_none());
        assert_eq!(view.y_scale().unwrap().expression(), "3");
        assert!((volume(&comp, id) - 768.0).abs() < 1e-9);
        assert!(ScaleFeature::set_to_uniform(&mut comp, id, r(0.5)).unwrap());
        let view = ScaleFeature::new(&comp, id);
        assert!(view.is_uniform());
        assert!(view.x_scale().is_none());
        assert!((volume(&comp, id) - 4.0).abs() < 1e-9);
        assert_eq!(
            ScaleFeature::set_to_uniform(&mut comp, id, r(0.0))
                .unwrap_err()
                .code(),
            FeatureErrorCode::InternalValidationError
        );
        assert!(ScaleFeature::new(&comp, id).is_uniform());
        // A uniform feature accepts a sketch; after switching to non-uniform
        // the same sketch is refused (false) and the entities stay.
        let body = comp.scale_state(id).unwrap().input_entities().to_vec();
        assert!(ScaleFeature::set_to_non_uniform(&mut comp, id, r(1.0), r(1.0), r(2.0)).unwrap());
        assert!(
            !ScaleFeature::set_input_entities(
                &mut comp,
                id,
                Some(vec![ScaleInputEntity::Sketch(1)])
            )
            .unwrap()
        );
        assert_eq!(
            ScaleFeature::new(&comp, id).input_entities(),
            body.as_slice()
        );
        assert!(ScaleFeature::set_to_uniform(&mut comp, id, r(1.0)).unwrap());
        assert!(
            ScaleFeature::set_input_entities(
                &mut comp,
                id,
                Some(vec![ScaleInputEntity::Sketch(1)])
            )
            .unwrap()
        );
    }

    #[test]
    fn scale_transform_fixes_the_point() {
        let p = Point3::new(1.0, 2.0, 3.0);
        let m = scale_transform(p, 2.0, [1.0, 1.0, 1.0]);
        let q = m.transform_point(p);
        assert!((q - p).length() < 1e-12);
        let r = m.transform_point(Point3::new(2.0, 2.0, 3.0));
        assert!((r.x - 3.0).abs() < 1e-12);
        let m = scale_transform(Point3::new(0.0, 0.0, 0.0), 2.0, [1.0, 3.0, 1.0]);
        assert!((m.transform_point(Point3::new(0.0, 1.0, 0.0)).y - 6.0).abs() < 1e-12);
    }
}
