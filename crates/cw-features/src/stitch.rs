//! The surface stitch feature: the `StitchFeatures` collection, the
//! `StitchFeatureInput` request builder and the `StitchFeature` readback
//! surface.
//!
//! A stitch sews open surface bodies together within a tolerance. When the
//! sewn faces close a volume the result is a solid, and only then can the
//! feature's operation be changed afterwards. The tolerance is a length
//! parameter with role `StitchingTolerence`. A direct design runs the sewing
//! without a feature, so `add` returns no feature there.

use cw_math::Point3;
use cw_math::eval::CurveEvaluator;
use cw_topology::BodyId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

/// Whether a raw operation value is one of the five feature operations.
const fn operation_in_range(value: i32) -> bool {
    matches!(value, 0..=4)
}

// ---------------------------------------------------------------------------
// The input object
// ---------------------------------------------------------------------------

/// The `StitchFeatureInput` request object.
#[derive(Clone, Debug)]
pub struct StitchFeatureInput {
    stitch_surfaces: Vec<BodyId>,
    tolerance: Option<ValueInput>,
    operation: i32,
    target_base_feature: Option<FeatureId>,
}

impl Default for StitchFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl StitchFeatureInput {
    /// A fresh input: no surfaces, no tolerance, operation new body, no target
    /// base feature.
    #[must_use]
    pub fn new() -> Self {
        Self {
            stitch_surfaces: Vec::new(),
            tolerance: None,
            operation: FeatureOperations::NewBodyFeatureOperation.api_value(),
            target_base_feature: None,
        }
    }

    /// `stitchSurfaces` (get).
    #[must_use]
    pub fn stitch_surfaces(&self) -> &[BodyId] {
        &self.stitch_surfaces
    }

    /// `stitchSurfaces` (set): a null list fails with code 3; an empty list
    /// is stored.
    ///
    /// # Errors
    /// Code 3 for a null list.
    pub fn set_stitch_surfaces(
        &mut self,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        let Some(surfaces) = surfaces else {
            return Err(FeatureError::NullArgument("stitchSurfaces"));
        };
        self.stitch_surfaces = surfaces;
        Ok(())
    }

    /// `tolerance` (get): null until set.
    #[must_use]
    pub const fn tolerance(&self) -> Option<&ValueInput> {
        self.tolerance.as_ref()
    }

    /// `tolerance` (set): a null value fails with code 3.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_tolerance(&mut self, tolerance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(tolerance) = tolerance else {
            return Err(FeatureError::NullArgument("tolerance"));
        };
        self.tolerance = Some(tolerance);
        Ok(())
    }

    /// `operation` (get): the raw stored integer.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// `operation` (get) as the typed value.
    #[must_use]
    pub const fn operation_typed(&self) -> Option<FeatureOperations> {
        FeatureOperations::from_api_value(self.operation)
    }

    /// `operation` (set) from the typed value.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation.api_value();
    }

    /// `operation` (set) from the raw integer: a value outside 0..=4 fails
    /// with code 3 and keeps the stored one.
    ///
    /// # Errors
    /// Code 3 for a value outside 0..=4.
    pub fn set_operation_raw(&mut self, operation: i32) -> Result<bool, FeatureError> {
        if !operation_in_range(operation) {
            let err = FeatureError::InvalidArgument("operation");
            record_feature_error(&err);
            return Err(err);
        }
        self.operation = operation;
        Ok(true)
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set): stores the reference, null included.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }
}

// ---------------------------------------------------------------------------
// The feature state
// ---------------------------------------------------------------------------

/// The stored state of a parametric stitch feature. Direct features carry
/// none.
#[derive(Clone, Debug)]
pub struct StitchState {
    stitch_surfaces: Vec<BodyId>,
    tolerance: Option<ValueInput>,
    operation: i32,
    solid_operation: bool,
    param_ids: Vec<crate::parameter::ParamId>,
}

impl StitchState {
    fn new(input: &StitchFeatureInput, surfaces: Vec<BodyId>, solid_operation: bool) -> Self {
        Self {
            stitch_surfaces: surfaces,
            tolerance: input.tolerance.clone(),
            operation: input.operation,
            solid_operation,
            param_ids: Vec::new(),
        }
    }

    /// The stitched surface bodies.
    #[must_use]
    pub fn stitch_surfaces(&self) -> &[BodyId] {
        &self.stitch_surfaces
    }

    /// The tolerance value the input carried.
    #[must_use]
    pub const fn tolerance(&self) -> Option<&ValueInput> {
        self.tolerance.as_ref()
    }

    /// The raw stored operation.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// Whether the sewn result closes a volume (a solid operation).
    #[must_use]
    pub const fn is_solid_operation(&self) -> bool {
        self.solid_operation
    }
}

// ---------------------------------------------------------------------------
// The collection
// ---------------------------------------------------------------------------

/// The `StitchFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct StitchFeatures<'a> {
    comp: &'a Component,
}

impl<'a> StitchFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Stitch)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range fails with code 3.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> Result<StitchFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(StitchFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: the exact match, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<StitchFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(StitchFeature::new(self.comp, id))
    }

    /// `createInput(stitchSurfaces, tolerance, operation)`.
    #[must_use]
    pub fn create_input(
        stitch_surfaces: Vec<BodyId>,
        tolerance: ValueInput,
        operation: FeatureOperations,
    ) -> StitchFeatureInput {
        let mut input = StitchFeatureInput::new();
        input.stitch_surfaces = stitch_surfaces;
        input.tolerance = Some(tolerance);
        input.operation = operation.api_value();
        input
    }

    /// `createInput` with raw arguments: a null surface list, then a null
    /// tolerance, then an operation outside 0..=4, each fail with code 3.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn create_input_raw(
        stitch_surfaces: Option<Vec<BodyId>>,
        tolerance: Option<ValueInput>,
        operation: i32,
    ) -> Result<StitchFeatureInput, FeatureError> {
        let result = (|| {
            let stitch_surfaces =
                stitch_surfaces.ok_or(FeatureError::NullArgument("stitchSurfaces"))?;
            let tolerance = tolerance.ok_or(FeatureError::NullArgument("tolerance"))?;
            if !operation_in_range(operation) {
                return Err(FeatureError::InvalidArgument("operation"));
            }
            let mut input = Self::create_input(
                stitch_surfaces,
                tolerance,
                FeatureOperations::NewBodyFeatureOperation,
            );
            input.operation = operation;
            Ok(input)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `add(input)`. See [`add_stitch`].
    ///
    /// # Errors
    /// As [`add_stitch`].
    pub fn add(
        comp: &mut Component,
        input: &StitchFeatureInput,
    ) -> Result<Option<FeatureId>, FeatureError> {
        add_stitch(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine
// ---------------------------------------------------------------------------

/// The role of the stitch tolerance parameter.
const STITCH_ROLES: &[&str] = &["StitchingTolerence"];

/// `add(input)`: creates the stitch, or on a direct design sews without a
/// feature and returns `None`.
///
/// # Errors
/// The target-base-feature check; code 2 for an empty surface list; code 3
/// for a solid body among the surfaces; code 2 for a tolerance that does not
/// evaluate.
pub fn add_stitch(
    comp: &mut Component,
    input: &StitchFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    let result = create_stitch(comp, input, None);
    if let Err(err) = &result {
        record_feature_error(err);
    }
    result
}

/// The checked surface list: empty is code 2, a solid body code 3, and
/// duplicates collapse.
fn checked_surfaces(comp: &Component, surfaces: &[BodyId]) -> Result<Vec<BodyId>, FeatureError> {
    if surfaces.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the stitch has no surface body",
        ));
    }
    comp.check_body_inputs(surfaces)?;
    let mut out: Vec<BodyId> = Vec::new();
    for body in surfaces {
        if comp
            .body_geometry(*body)
            .is_some_and(|g| crate::topology_query::is_solid(g.topology()))
        {
            return Err(FeatureError::InvalidArgument(
                "a solid body cannot be stitched",
            ));
        }
        if !out.contains(body) {
            out.push(*body);
        }
    }
    Ok(out)
}

/// The free edges of a body as (start, end, mid) points.
fn free_edge_points(body: &cw_brep::BRepBody) -> Vec<(Point3, Point3, Point3)> {
    let topo = body.topology();
    body.edges()
        .into_iter()
        .filter(|e| crate::topology_query::is_free_edge(topo, *e))
        .filter_map(|e| {
            let edge = body.edge(e)?;
            let start = body.vertex(edge.start)?.point;
            let end = body.vertex(edge.end)?.point;
            let curve = edge.curve.as_ref()?;
            let t0 = curve.parameter_at_point(start).ok()?;
            let mut t1 = curve.parameter_at_point(end).ok()?;
            if (t1 - t0).abs() <= f64::EPSILON {
                t1 = curve.parameter_extents()?.1;
            }
            let mid = curve.point_at(0.5 * (t0 + t1)).ok()?;
            Some((start, end, mid))
        })
        .collect()
}

/// Whether sewing the surfaces within `tolerance` closes a volume: every free
/// edge meets another free edge end to end and along its middle.
fn sewing_closes<'b>(
    geometry_of: impl Fn(BodyId) -> Option<&'b cw_brep::BRepBody>,
    surfaces: &[BodyId],
    tolerance: f64,
) -> bool {
    let mut edges = Vec::new();
    for body in surfaces {
        let Some(geometry) = geometry_of(*body) else {
            return false;
        };
        edges.extend(free_edge_points(geometry));
    }
    if edges.is_empty() {
        return false;
    }
    let near = |a: Point3, b: Point3| a.distance_to(b) <= tolerance;
    let mut used = vec![false; edges.len()];
    for i in 0..edges.len() {
        if used[i] {
            continue;
        }
        let (s, e, m) = edges[i];
        let partner = (0..edges.len()).find(|&j| {
            j != i && !used[j] && {
                let (s2, e2, m2) = edges[j];
                near(m, m2) && ((near(s, s2) && near(e, e2)) || (near(s, e2) && near(e, s2)))
            }
        });
        let Some(j) = partner else {
            return false;
        };
        used[i] = true;
        used[j] = true;
    }
    true
}

/// The creation, and with `editing` the rebuild of that feature in edit mode
/// (where a new-component operation is refused).
fn create_stitch(
    comp: &mut Component,
    input: &StitchFeatureInput,
    editing: Option<FeatureId>,
) -> Result<Option<FeatureId>, FeatureError> {
    if editing.is_none()
        && let Some(target) = input.target_base_feature
    {
        comp.check_target_base_feature(target)?;
    }
    let surfaces = checked_surfaces(comp, &input.stitch_surfaces)?;
    let tolerance = match &input.tolerance {
        Some(ValueInput::Real(v)) => *v,
        Some(ValueInput::Expression(text)) => comp
            .params()
            .evaluate(text, "cm", comp.document_units())
            .map_err(|_| FeatureError::InternalValidation("the tolerance does not evaluate"))?,
        None => {
            return Err(FeatureError::InternalValidation(
                "the stitch has no tolerance",
            ));
        }
    };
    if editing.is_some()
        && input.operation == FeatureOperations::NewComponentFeatureOperation.api_value()
    {
        return Err(FeatureError::InvalidArgument("invalid operation type"));
    }
    if let Some(id) = editing {
        // The edit reads the surfaces the feature read at its position.
        let inputs = comp.feature_inputs(id).cloned().unwrap_or_default();
        let solid = if inputs.is_empty() {
            sewing_closes(|b| comp.body_geometry(b), &surfaces, tolerance)
        } else {
            sewing_closes(|b| inputs.body(b), &surfaces, tolerance)
        };
        if let Some(state) = comp.stitch_state_mut(id) {
            state.stitch_surfaces.clone_from(&surfaces);
            state.tolerance = input.tolerance.clone();
            state.operation = input.operation;
            state.solid_operation = solid;
        }
        crate::body_ops::recompute_with(comp, id, |_, inputs| {
            plan_stitch(inputs, &surfaces, tolerance)
        });
        return Ok(Some(id));
    }
    let solid = sewing_closes(|b| comp.body_geometry(b), &surfaces, tolerance);
    // The sewing runs as part of the creation.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan_stitch(&inputs, &surfaces, tolerance)?;
    if !comp.is_parametric_component() {
        if let Some(outcome) = planned {
            crate::body_ops::apply_bodies(comp, outcome);
        }
        return Ok(None);
    }
    let id = comp.add_feature_with_roles(FeatureClass::Stitch, STITCH_ROLES);
    let param_ids: Vec<crate::parameter::ParamId> =
        comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
            FeatureError::InternalValidation("the new stitch feature is not live"),
        )?;
    if let (Some(pid), Some(value)) = (param_ids.first(), input.tolerance.as_ref()) {
        comp.write_value(*pid, value);
    }
    let mut state = StitchState::new(input, surfaces, solid);
    state.param_ids = param_ids;
    comp.set_stitch_state(id, state);
    comp.set_feature_inputs(id, inputs);
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(Some(id))
}

/// The stitch compute: the surfaces are sewn within the tolerance into one
/// new body, which replaces them. `None` when no surface has geometry (the
/// handle-only model).
///
/// # Errors
/// As [`crate::surface_ops::sew`].
fn plan_stitch(
    inputs: &crate::body_ops::InputSnapshot,
    surfaces: &[BodyId],
    tolerance: f64,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    let sheets: Vec<&cw_brep::BRepBody> = surfaces.iter().filter_map(|b| inputs.body(*b)).collect();
    if sheets.is_empty() {
        return Ok(None);
    }
    let sewn = crate::surface_ops::sew(&sheets, tolerance)?;
    Ok(Some(crate::body_ops::BodyOutcome {
        bodies: vec![(None, sewn)],
        removed: surfaces.to_vec(),
        new_component: false,
    }))
}

// ---------------------------------------------------------------------------
// The feature view
// ---------------------------------------------------------------------------

/// The `StitchFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct StitchFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> StitchFeature<'a> {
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

    fn state(&self) -> Result<&'a StitchState, FeatureError> {
        self.comp
            .stitch_state(self.feature)
            .ok_or(FeatureError::InternalValidation(
                "the stitch has no feature data",
            ))
    }

    /// `stitchSurfaces` (get): needs the timeline rolled to the feature
    /// (code 3); a stitch whose surfaces no longer resolve is code 2.
    ///
    /// # Errors
    /// As above.
    pub fn stitch_surfaces(&self) -> Result<Vec<BodyId>, FeatureError> {
        let result = (|| {
            if self.comp.rollback_state(self.feature) != crate::rollback::RollBackState::RolledBack
                && self.comp.rollback_state(self.feature)
                    != crate::rollback::RollBackState::RolledBackSuppressed
            {
                return Err(FeatureError::NotRolledBack);
            }
            let state = self.state()?;
            if state.stitch_surfaces.is_empty() {
                return Err(FeatureError::InternalValidation(
                    "the stitch has no surface body",
                ));
            }
            Ok(state.stitch_surfaces.clone())
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `tolerance`: the tolerance parameter; code 2 on a direct feature.
    ///
    /// # Errors
    /// Code 2 when the feature has no tolerance parameter.
    pub fn tolerance(&self) -> Result<&'a ModelParameter, FeatureError> {
        let found = self.feature().and_then(|feature| {
            feature.parameters().iter().find_map(|pid| {
                self.comp
                    .param(*pid)
                    .filter(|p| p.role() == STITCH_ROLES[0])
            })
        });
        found.ok_or_else(|| {
            let err = FeatureError::InternalValidation("the stitch has no tolerance parameter");
            record_feature_error(&err);
            err
        })
    }

    /// `operation` (get): code 2 on a direct feature.
    ///
    /// # Errors
    /// Code 2 when the feature has no data.
    pub fn operation(&self) -> Result<i32, FeatureError> {
        let result = self.state().map(StitchState::operation);
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `stitchSurfaces` (set): the edit gate (code 3), then a null list
    /// (code 3), then the rebuild with the new surfaces.
    ///
    /// # Errors
    /// As above, and the creation checks of the rebuild.
    pub fn set_stitch_surfaces(
        comp: &mut Component,
        feature: FeatureId,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<bool, FeatureError> {
        let result = (|| {
            comp.rollback_state(feature).check()?;
            let surfaces =
                surfaces.ok_or(FeatureError::InvalidArgument("invalid parameter value"))?;
            let mut input = Self::edit_input(comp, feature)?;
            input.stitch_surfaces = surfaces;
            create_stitch(comp, &input, Some(feature))?;
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// `operation` (set) from the typed value.
    ///
    /// # Errors
    /// As [`StitchFeature::set_operation_raw`].
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<bool, FeatureError> {
        Self::set_operation_raw(comp, feature, operation.api_value())
    }

    /// `operation` (set) from the raw integer, in order: a direct feature is
    /// code 2; a stitch whose result is not a solid is code 3; the edit gate
    /// (code 3); a value outside 0..=4 (code 3); the rebuild, which refuses
    /// a new-component operation (code 3).
    ///
    /// # Errors
    /// As above.
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<bool, FeatureError> {
        let result = (|| {
            let solid = comp
                .stitch_state(feature)
                .ok_or(FeatureError::InternalValidation(
                    "the stitch has no feature data",
                ))?
                .is_solid_operation();
            if !solid {
                return Err(FeatureError::InvalidArgument("cannot perform operation"));
            }
            comp.rollback_state(feature).check()?;
            if !operation_in_range(value) {
                return Err(FeatureError::InvalidArgument("invalid parameter value"));
            }
            let mut input = Self::edit_input(comp, feature)?;
            input.operation = value;
            create_stitch(comp, &input, Some(feature))?;
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// The input rebuilt from the feature's stored data.
    fn edit_input(
        comp: &Component,
        feature: FeatureId,
    ) -> Result<StitchFeatureInput, FeatureError> {
        let state = comp
            .stitch_state(feature)
            .ok_or(FeatureError::InternalValidation(
                "the stitch has no feature data",
            ))?;
        let mut input = StitchFeatureInput::new();
        input.stitch_surfaces = state.stitch_surfaces.clone();
        input.tolerance = state.tolerance.clone();
        input.operation = state.operation;
        Ok(input)
    }
}
