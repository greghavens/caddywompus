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
//!   order; otherwise it stores the three axis factors, clears the uniform
//!   flag and keeps the previous scalar (it does not look at the entities).
//!   `point` (set): null → code 3.
//! - Every ValueInput getter of the input raises code 2 when its value was
//!   never set: a uniform input's `xScale` is an error, a fresh non-uniform
//!   input's `scaleFactor` still reads the `createInput` value.
//! - The creation step (`add` and every feature edit), in order: an entity
//!   the design kind and mode do not accept → code 3 (bodies, T-Spline and
//!   mesh bodies always; sketches in uniform mode; the root component and
//!   occurrences in a direct design, uniform mode); no usable entity → code
//!   2; a point that does not resolve → code 3; a factor in use at or below
//!   zero → code 3; a refused request (a singular matrix) → code 3.
//! - `add` returns null in a direct design, even when it succeeds. In a
//!   parametric design the feature allocates only the parameters its mode
//!   uses: `ScaleFactor` for a uniform scale, `ScaleX`, `ScaleY`, `ScaleZ`
//!   (in that order) for a non-uniform one, all unitless.
//! - Feature getters: `scaleFactor`, `xScale`, `yScale`, `zScale` read the
//!   parameter the stored feature holds in that slot and do not test
//!   `isUniform`; null without an error when the design is direct or the
//!   slot is empty. `isUniform` reads the stored mode flag (false for a
//!   direct design). `setToUniform(factor)`: null → code 3, then the
//!   roll-back gate (code 3), then the creation step (code 3, nothing
//!   changes). `setToNonUniform(x, y, z)`: x, y, z null checks in order
//!   (code 3), then the same gate and creation step. A mode switch creates
//!   the new mode's parameters and deletes the old ones; an edit in the same
//!   mode rewrites the parameters in place. `inputEntities` and `point`
//!   setters need the roll-back too.
//! - Compute: no resolving point fails ("no reference point"); no input
//!   entity that resolves fails ("no target body"), both code 3 here. All
//!   four factors start at 1.0; a uniform scale reads only the single
//!   factor, a non-uniform one only x, y, z. The transform moves the point
//!   to the origin, applies the diagonal (uniform factor × x, y, z) and
//!   moves back. When the mean of the three effective scales is at or below
//!   10⁻⁶ the scaling is dropped and only the rigid part applies (the body
//!   keeps its size and moves by `P − S·P`); below 10⁻¹⁰ the matrix is
//!   singular and the request fails (code 3). The body copies are
//!   transformed through the `cw-brep` `transform` operation; sketches,
//!   T-Spline and mesh bodies, the root component and occurrences are
//!   listed with the transform for their owner to apply in place.
//! - Fixture (§22.1 items 14/44/45): the 4 × 4 × 2 box scaled uniformly by 2
//!   about the origin has volume 256 and only the scalar parameter;
//!   non-uniform (2, 3, 4) gives 768, a null scalar and three axis
//!   parameters in order. Uniform factors at or below 10⁻⁶ leave the box
//!   geometry unchanged with a healthy feature; 1.0001 × 10⁻⁶ already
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

/// The absolute limit on the mean of the three effective axis scales at or
/// below which the scaling is dropped and only the rigid part of the
/// transform applies (§22.1 item 14: 10⁻⁶ left the box unchanged, 1.0001 ×
/// 10⁻⁶ scaled it). It is the kernel's length tolerance, independent of the
/// body size; a mean within it of 1 with axes agreeing within it applies no
/// scale at all.
pub const UNCHANGED_SCALE_LIMIT: f64 = 1e-6;

/// Below this effective axis scale the transform is singular and the request
/// fails (code 3); between it and [`UNCHANGED_SCALE_LIMIT`] the feature is
/// healthy and the body keeps its size.
pub const SINGULAR_SCALE_LIMIT: f64 = 1e-10;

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

    /// Whether the creation step accepts this entity (§9.3): bodies, T-Spline
    /// bodies and mesh bodies (the mesh path has no design-kind check) in
    /// every design and mode; sketches in uniform mode; the root component
    /// and occurrences in a direct design, uniform mode only.
    #[must_use]
    pub const fn accepted(self, parametric: bool, uniform: bool) -> bool {
        match self {
            Self::Body(_) | Self::TSplineBody(_) | Self::MeshBody(_) => true,
            Self::Sketch(_) => uniform,
            Self::RootComponent | Self::Occurrence(_) => !parametric && uniform,
        }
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

    /// `setToNonUniform(x, y, z)`: null x, y, z → code 3 in that order;
    /// otherwise the axis factors are stored, the uniform flag cleared and
    /// the scalar kept. The setter does not look at the entities: an input
    /// with a sketch or a component is refused later, at `add` (code 3).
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

const UNIFORM_ROLES: [&str; 1] = ["ScaleFactor"];
const AXIS_ROLES: [&str; 3] = ["ScaleX", "ScaleY", "ScaleZ"];

/// Evaluates a ValueInput factor (unitless) without allocating a parameter.
fn factor_value(comp: &Component, value: &ValueInput) -> Result<f64, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp.params().evaluate(text, "", &context),
    }
}

/// Whether an entity resolves in the current design (a usable target).
fn entity_resolves(comp: &Component, entity: ScaleInputEntity) -> bool {
    match entity {
        ScaleInputEntity::Body(b) => comp.resolve_body(b).is_some(),
        ScaleInputEntity::Occurrence(o) => comp.resolve_occurrence(o).is_some(),
        ScaleInputEntity::Sketch(_)
        | ScaleInputEntity::TSplineBody(_)
        | ScaleInputEntity::MeshBody(_)
        | ScaleInputEntity::RootComponent => true,
    }
}

/// The creation step shared by `add` and the feature edits (§9.3), in its
/// order: every entity must be accepted for the design kind and mode (code
/// 3); at least one must remain usable (code 2); the point must resolve
/// (code 3); every factor in use must be strictly positive (code 3).
fn check_request(
    comp: &Component,
    entities: &[ScaleInputEntity],
    point: ScalePoint,
    uniform: bool,
    factors: &[f64],
) -> Result<Point3, FeatureError> {
    let parametric = comp.is_parametric_component();
    if entities.iter().any(|e| !e.accepted(parametric, uniform)) {
        return Err(FeatureError::InvalidArgument("inputEntities"));
    }
    if !entities.iter().any(|e| entity_resolves(comp, *e)) {
        return Err(FeatureError::InternalValidation(
            "the scale has no usable input entity",
        ));
    }
    let position = point
        .position(comp)
        .ok_or(FeatureError::InvalidArgument("point"))?;
    if factors.iter().any(|f| f.is_nan() || *f <= 0.0) {
        return Err(FeatureError::InvalidArgument("scaleFactor"));
    }
    Ok(position)
}

/// The add-time checks of an input: removed bodies or occurrences (code 3),
/// then the shared creation step, then the request itself (a singular
/// transform fails with code 3).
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
    let (uniform, axes) = if input.is_uniform {
        let factor = input
            .scale_factor
            .as_ref()
            .ok_or(FeatureError::InvalidArgument("scaleFactor"))?;
        (factor_value(comp, factor)?, [1.0; 3])
    } else {
        let axes = input
            .axis_factors
            .as_ref()
            .ok_or(FeatureError::InvalidArgument("xScale"))?;
        (
            1.0,
            [
                factor_value(comp, &axes[0])?,
                factor_value(comp, &axes[1])?,
                factor_value(comp, &axes[2])?,
            ],
        )
    };
    let factors: Vec<f64> = if input.is_uniform {
        vec![uniform]
    } else {
        axes.to_vec()
    };
    let point = check_request(
        comp,
        &input.input_entities,
        input.point,
        input.is_uniform,
        &factors,
    )?;
    run_request(comp, &input.input_entities, point, uniform, axes).map(|_| ())
}

/// `ScaleFeatures.add(input)` (§9.3): creates the feature. A direct design
/// returns `Ok(None)` even when the scale succeeds; failures are recorded
/// in the last-error sink.
///
/// # Errors
/// Code 3 for a removed body or occurrence, an entity the design kind or
/// mode does not accept, a point that does not resolve, a factor at or below
/// zero, or a refused request; code 2 when no entity is usable.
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

    /// The evaluated factors of the stored state: (uniform, axes, the factors
    /// in use).
    fn state_factors(
        comp: &Component,
        state: &ScaleState,
    ) -> Result<(f64, [f64; 3], Vec<f64>), FeatureError> {
        let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let mut uniform = 1.0;
        let mut axes = [1.0; 3];
        if state.is_uniform {
            if let Some(pid) = state.scale_factor {
                uniform = comp.params().value(pid, &context)?;
            }
            Ok((uniform, axes, vec![uniform]))
        } else {
            if let Some(pids) = state.axis_factors {
                for (slot, pid) in axes.iter_mut().zip(pids) {
                    *slot = comp.params().value(pid, &context)?;
                }
            }
            Ok((uniform, axes, axes.to_vec()))
        }
    }

    /// Runs the creation step on an edited copy of the state (code 3 when
    /// the edit is refused; nothing changes then).
    fn check_edit(
        comp: &Component,
        state: &ScaleState,
        uniform: f64,
        axes: [f64; 3],
    ) -> Result<(), FeatureError> {
        let factors: Vec<f64> = if state.is_uniform {
            vec![uniform]
        } else {
            axes.to_vec()
        };
        let point = check_request(
            comp,
            &state.input_entities,
            state.point,
            state.is_uniform,
            &factors,
        )
        .map_err(|e| match e {
            FeatureError::InternalValidation(_) => {
                FeatureError::RequestFailed("the scale edit has no usable input entity")
            }
            other => other,
        })?;
        run_request(comp, &state.input_entities, point, uniform, axes).map(|_| ())
    }

    /// `inputEntities` (set, gated): null → code 3, then the roll-back gate,
    /// then the creation step on the edited feature (an entity the mode or
    /// design kind does not accept fails with code 3).
    ///
    /// # Errors
    /// Code 3 for a null collection, a feature that cannot be edited, a
    /// removed body or occurrence, or a refused edit.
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
        let mut edited = state.clone();
        edited.input_entities = entities;
        let (uniform, axes, _) = Self::state_factors(comp, &edited)?;
        Self::check_edit(comp, &edited, uniform, axes)?;
        if let Some(state) = comp.scale_state_mut(feature) {
            *state = edited;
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

    /// `setToUniform(scaleFactor)`: null → code 3, then the roll-back gate,
    /// then the creation step with the new factor (a factor at or below zero
    /// fails with code 3 and changes nothing). A non-uniform feature gets a
    /// new `ScaleFactor` parameter and loses its three axis parameters; a
    /// uniform one keeps its parameter and rewrites it.
    ///
    /// # Errors
    /// Code 3 for a null factor, a feature that cannot be edited, or a
    /// refused edit.
    pub fn set_to_uniform(
        comp: &mut Component,
        feature: FeatureId,
        factor: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let factor = factor.ok_or(FeatureError::NullArgument("scaleFactor"))?;
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.scale_state(feature).cloned() else {
            return Err(FeatureError::RequestFailed("the uniform scale edit failed"));
        };
        let value = factor_value(comp, &factor)?;
        let mut edited = state.clone();
        edited.is_uniform = true;
        Self::check_edit(comp, &edited, value, [1.0; 3])?;
        let scalar = match state.scale_factor {
            Some(pid) => pid,
            None => comp.allocate_param(UNIFORM_ROLES[0], "1"),
        };
        if let Some(param) = comp.param_mut(scalar) {
            param.set_expression(&value_text(&factor));
        }
        for pid in state.axis_factors.into_iter().flatten() {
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
    /// then the roll-back gate, then the creation step in non-uniform mode
    /// (a sketch or component input, or a factor at or below zero, fails
    /// with code 3 and changes nothing). A uniform feature gets three new
    /// axis parameters and loses its `ScaleFactor`; a non-uniform one
    /// rewrites its axis parameters in place.
    ///
    /// # Errors
    /// Code 3 for a null factor, a feature that cannot be edited, or a
    /// refused edit.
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
        let Some(state) = comp.scale_state(feature).cloned() else {
            return Err(FeatureError::RequestFailed(
                "the non-uniform scale edit failed",
            ));
        };
        let axes_values = [
            factor_value(comp, &x)?,
            factor_value(comp, &y)?,
            factor_value(comp, &z)?,
        ];
        let mut edited = state.clone();
        edited.is_uniform = false;
        Self::check_edit(comp, &edited, 1.0, axes_values)?;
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
        if let Some(pid) = state.scale_factor {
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

/// The transform the kernel applies for a scale matrix (§22.1 item 14): when
/// the mean of the three effective axis scales is at or below
/// [`UNCHANGED_SCALE_LIMIT`] the scaling is dropped and only the rigid part
/// (here the translation `P − S·P`) applies; when the mean is within that
/// limit of 1 and the axes agree within it, nothing applies.
///
/// # Errors
/// Code 3 when an effective axis scale is below [`SINGULAR_SCALE_LIMIT`]
/// (a singular matrix).
pub fn applied_scale_transform(
    point: Point3,
    uniform: f64,
    axes: [f64; 3],
) -> Result<Matrix4, FeatureError> {
    let s = [uniform * axes[0], uniform * axes[1], uniform * axes[2]];
    if s.iter().any(|v| v.abs() < SINGULAR_SCALE_LIMIT) {
        return Err(FeatureError::RequestFailed("the scale matrix is singular"));
    }
    let mean = (s[0] + s[1] + s[2]) / 3.0;
    let agree = (s[0] - s[1]).abs() <= UNCHANGED_SCALE_LIMIT
        && (s[1] - s[2]).abs() <= UNCHANGED_SCALE_LIMIT
        && (s[0] - s[2]).abs() <= UNCHANGED_SCALE_LIMIT;
    if agree && (mean - 1.0).abs() <= UNCHANGED_SCALE_LIMIT {
        return Ok(Matrix4::IDENTITY);
    }
    let full = scale_transform(point, uniform, axes);
    if mean <= UNCHANGED_SCALE_LIMIT {
        let p = point.as_vector();
        let moved = cw_math::Vector3::new(p.x * s[0], p.y * s[1], p.z * s[2]);
        return Ok(Matrix4::from_translation(p - moved));
    }
    Ok(full)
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
    /// The transform the scale applies to its targets.
    pub transform: Matrix4,
    /// The scaled copies of the input bodies that carry geometry.
    pub bodies: Vec<ScaledBody>,
    /// The targets whose geometry lives outside this layer (sketches,
    /// T-Spline bodies, mesh bodies, the root component, occurrences), in
    /// input order: their owner applies [`ScaleComputed::transform`] in
    /// place. A sketch's points and curves scale about the point's
    /// projection onto the sketch plane and the plane moves, so the overall
    /// effect is this 3D transform.
    pub other_targets: Vec<ScaleInputEntity>,
}

/// Runs the scale request on resolved targets.
fn run_request(
    comp: &Component,
    entities: &[ScaleInputEntity],
    point: Point3,
    uniform: f64,
    axes: [f64; 3],
) -> Result<ScaleComputed, FeatureError> {
    let transform = applied_scale_transform(point, uniform, axes)?;
    let mut bodies = Vec::new();
    let mut other_targets = Vec::new();
    for entity in entities {
        if !entity_resolves(comp, *entity) {
            continue;
        }
        let ScaleInputEntity::Body(body) = *entity else {
            other_targets.push(*entity);
            continue;
        };
        let Some(body) = comp.resolve_body(body) else {
            continue;
        };
        let Some(geometry) = comp.body_geometry(body) else {
            continue;
        };
        let mut copy = geometry.clone();
        copy.set_is_transient(true);
        TemporaryBRepManager::get()
            .transform(Some(&mut copy), Some(transform))
            .map_err(|_| FeatureError::RequestFailed("the scale transform was refused"))?;
        let volume = crate::polyhedral::signed_volume(copy.topology()).ok();
        bodies.push(ScaledBody {
            body,
            geometry: copy,
            volume,
        });
    }
    Ok(ScaleComputed {
        transform,
        bodies,
        other_targets,
    })
}

/// Computes a parametric scale feature: every input body with geometry is
/// copied and transformed; the other targets are listed with the transform.
///
/// # Errors
/// Code 3 ("no reference point") when the point does not resolve, code 3
/// ("no target body") when no input entity resolves, code 3 for a singular
/// or refused transform; code 6 when a factor does not evaluate.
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
    if !state
        .input_entities
        .iter()
        .any(|e| entity_resolves(comp, *e))
    {
        return Err(FeatureError::RequestFailed("the scale has no target body"));
    }
    // All four factors start at 1.0; each mode reads only its own.
    let (uniform, axes, _) = ScaleFeature::state_factors(comp, state)?;
    run_request(comp, &state.input_entities, point, uniform, axes)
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
        // The input setter does not look at the entities; `add` refuses a
        // sketch in non-uniform mode (code 3).
        input
            .set_input_entities(Some(vec![ScaleInputEntity::Sketch(3)]))
            .unwrap();
        assert!(input.set_to_non_uniform(r(2.0), r(3.0), r(4.0)).unwrap());
        assert!(!input.is_uniform());
        let mut comp = Component::new();
        assert_eq!(
            add_scale(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        input.set_scale_factor(r(2.0)).unwrap();
        assert!(add_scale(&mut comp, &input).unwrap().is_some());
    }

    #[test]
    fn uniform_two_about_the_origin_gives_256() {
        let mut comp = Component::new();
        let id = uniform(&mut comp, 2.0).unwrap().unwrap();
        assert!((volume(&comp, id) - 256.0).abs() < 1e-9);
        let view = ScaleFeatures::new(&comp).item(0).unwrap();
        assert!(view.is_uniform());
        assert_eq!(view.scale_factor().unwrap().role(), "ScaleFactor");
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
        assert_eq!(view.x_scale().unwrap().role(), "ScaleX");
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
    fn parametric_designs_refuse_components_but_take_meshes() {
        let mut comp = Component::new();
        let input = |entity| {
            ScaleFeatures::create_input(
                Some(vec![entity]),
                Some(origin()),
                Some(ValueInput::Real(2.0)),
            )
            .unwrap()
        };
        let root = input(ScaleInputEntity::RootComponent);
        assert_eq!(
            add_scale(&mut comp, &root).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        // The mesh path has no design-kind check.
        let mesh = add_scale(&mut comp, &input(ScaleInputEntity::MeshBody(1)))
            .unwrap()
            .unwrap();
        let computed = compute_scale(&comp, mesh).unwrap();
        assert_eq!(computed.other_targets, vec![ScaleInputEntity::MeshBody(1)]);
        let mut direct = Component::new_direct();
        assert_eq!(add_scale(&mut direct, &root).unwrap(), None);
        // A direct design takes the root component in uniform mode only.
        let mut non_uniform = root.clone();
        non_uniform
            .set_to_non_uniform(
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(2.0)),
                Some(ValueInput::Real(1.0)),
            )
            .unwrap();
        assert_eq!(
            add_scale(&mut direct, &non_uniform).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn no_usable_entity_fails_add_with_code_2() {
        let mut comp = Component::new();
        let input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(BodyId::new(55))]),
            Some(origin()),
            Some(ValueInput::Real(2.0)),
        )
        .unwrap();
        assert_eq!(
            add_scale(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        let empty =
            ScaleFeatures::create_input(Some(vec![]), Some(origin()), Some(ValueInput::Real(2.0)))
                .unwrap();
        assert_eq!(
            add_scale(&mut comp, &empty).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn tiny_mean_scales_keep_the_size_but_move_with_the_point() {
        let p = Point3::new(1.0, 2.0, 3.0);
        // At the limit only the translation P − S·P applies.
        let m = applied_scale_transform(p, 1e-6, [1.0; 3]).unwrap();
        let q = m.transform_point(Point3::new(0.0, 0.0, 0.0));
        assert!((q - Point3::new(1.0 - 1e-6, 2.0 - 2e-6, 3.0 - 3e-6)).length() < 1e-15);
        let r = m.transform_point(Point3::new(1.0, 0.0, 0.0));
        assert!(((r - q).length() - 1.0).abs() < 1e-15);
        // A factor within the limit of 1 applies nothing.
        assert_eq!(
            applied_scale_transform(p, 1.0 + 5e-7, [1.0; 3]).unwrap(),
            Matrix4::IDENTITY
        );
        // A singular matrix is refused with code 3.
        assert_eq!(
            applied_scale_transform(p, 5e-11, [1.0; 3])
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        // A non-uniform scale with a tiny axis but a larger mean still scales.
        let m = applied_scale_transform(Point3::new(0.0, 0.0, 0.0), 1.0, [1e-7, 1.0, 1.0]).unwrap();
        assert!((m.transform_point(Point3::new(0.0, 2.0, 0.0)).y - 2.0).abs() < 1e-15);
        assert!(m.transform_point(Point3::new(1.0, 0.0, 0.0)).x < 1e-6);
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
        // A factor at or below zero is refused by the creation step (code 3)
        // and nothing changes.
        let scalar = ScaleFeature::new(&comp, id)
            .scale_factor()
            .unwrap()
            .name()
            .to_owned();
        for bad in [0.0, -1.0] {
            assert_eq!(
                ScaleFeature::set_to_uniform(&mut comp, id, r(bad))
                    .unwrap_err()
                    .code(),
                FeatureErrorCode::BadApiCallError
            );
            assert_eq!(
                ScaleFeature::set_to_non_uniform(&mut comp, id, r(1.0), r(bad), r(1.0))
                    .unwrap_err()
                    .code(),
                FeatureErrorCode::BadApiCallError
            );
        }
        let view = ScaleFeature::new(&comp, id);
        assert!(view.is_uniform());
        assert_eq!(view.scale_factor().unwrap().name(), scalar);
        assert_eq!(view.scale_factor().unwrap().expression(), "0.5");
        // A uniform edit keeps the parameter and its name.
        assert!(ScaleFeature::set_to_uniform(&mut comp, id, r(2.0)).unwrap());
        assert_eq!(
            ScaleFeature::new(&comp, id).scale_factor().unwrap().name(),
            scalar
        );
        // A uniform feature accepts a sketch; after switching to non-uniform
        // the same sketch is refused by the creation step (code 3) and the
        // entities stay.
        let body = comp.scale_state(id).unwrap().input_entities().to_vec();
        assert!(ScaleFeature::set_to_non_uniform(&mut comp, id, r(1.0), r(1.0), r(2.0)).unwrap());
        assert_eq!(
            ScaleFeature::set_input_entities(
                &mut comp,
                id,
                Some(vec![ScaleInputEntity::Sketch(1)])
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            ScaleFeature::new(&comp, id).input_entities(),
            body.as_slice()
        );
        assert!(ScaleFeature::set_to_uniform(&mut comp, id, r(1.0)).unwrap());
        let sketch_and_body = vec![body[0], ScaleInputEntity::Sketch(1)];
        assert!(ScaleFeature::set_input_entities(&mut comp, id, Some(sketch_and_body)).unwrap());
        // Switching a feature that scales a sketch to non-uniform is refused.
        assert_eq!(
            ScaleFeature::set_to_non_uniform(&mut comp, id, r(1.0), r(2.0), r(1.0))
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            compute_scale(&comp, id).unwrap().other_targets,
            vec![ScaleInputEntity::Sketch(1)]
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
