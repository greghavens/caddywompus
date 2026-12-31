//! The arrange feature record, its collection and the solve.
//!
//! `ArrangeFeatures.add` turns an input into a feature: every value becomes a model
//! parameter (names from the design's allocator, in the reference allocation order), the
//! solver runs, and occurrences are copied or moved. Solve problems are not API failures:
//! they are recorded as keyed messages that drive the feature's health, as the reference
//! solvers report them. Editing a definition, envelope, component or parameter marks the
//! feature for recompute; the design layer calls [`ArrangeFeature::compute`] when it
//! recomputes the timeline. A compute whose inputs hash the same as the last solve keeps
//! that solve (and its copies) instead of solving again.

use cw_expr::{VariableResolver, VariableValues};
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::UnitContext;

use super::input::{
    ArrangeComponentMut, ArrangeComponents, ArrangeFeatureInput, ComponentContext,
    DEFAULT_CLEARANCE, DEFAULT_SHEET_QUANTITY, EnvelopeInputKind,
};
use super::report::{Envelope2DStats, Stats2D, Stats3D, statistics_2d, statistics_3d};
use super::solver::{
    BoxPackingEngine, BoxPackingJob, BoxPart, Rect2, SheetPackingEngine, SheetPackingJob,
    SheetPart, SheetStock, engine_parameters, is_rectangular, keys, region_is_usable,
    usable_region,
};
use super::{
    ArrangeHost, ArrangeParamRole, ArrangeParameter, ParameterNames, evaluate_role,
    value_expression,
};
use crate::enums::{ArrangePriority, ArrangeRotationType, ArrangeSolverType, FeatureHealthState};
use crate::error::{ApiError, ApiResult};
use crate::host::{BoundingBlock, EntityRef, OccurrencePath};

/// How serious a solve message is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// The feature is in error.
    Error,
    /// The feature computed with a warning.
    Warning,
    /// A note with no effect on the feature health.
    Info,
}

/// One message of a solve: an error-table key, optionally tied to an occurrence and with
/// a detail (the item name for messages that name one).
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeMessage {
    /// The key.
    pub key: &'static str,
    /// Error, warning or information.
    pub severity: Severity,
    /// The occurrence the message is about.
    pub occurrence: Option<OccurrencePath>,
    /// The substituted detail.
    pub detail: Option<String>,
}

impl ArrangeMessage {
    fn error(key: &'static str) -> Self {
        Self {
            key,
            severity: Severity::Error,
            occurrence: None,
            detail: None,
        }
    }

    fn about(key: &'static str, severity: Severity, occurrence: &OccurrencePath) -> Self {
        Self {
            key,
            severity,
            occurrence: Some(occurrence.clone()),
            detail: None,
        }
    }
}

/// The 2D global settings of an existing feature (`Arrange2DDefinition`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Arrange2DSettings {
    /// `globalRotation`.
    pub global_rotation: ArrangeRotationType,
    /// `isGlobalDirectionFaceUp`.
    pub is_global_direction_face_up: bool,
    /// `isPartInPartAllowed`.
    pub is_part_in_part_allowed: bool,
}

/// The envelope definition of an existing feature; its values are model parameters.
#[derive(Clone, Debug, PartialEq)]
pub enum EnvelopeSpec {
    /// `ArrangePlaneEnvelopeDefinition`.
    Plane {
        /// The construction plane.
        plane: EntityRef,
    },
    /// `ArrangeProfileOrFaceEnvelopeDefinition`.
    ProfileOrFace {
        /// `profilesAndFaces`.
        profiles_and_faces: Vec<EntityRef>,
    },
    /// `Arrange3DEnvelopeDefinition`.
    Box3D {
        /// The construction plane.
        plane: EntityRef,
    },
}

/// The kind-specific part of a result envelope.
#[derive(Clone, Debug, PartialEq)]
pub enum ArrangeResultKind {
    /// `ArrangePlaneResultEnvelope`: the sheet rectangle in the plane's coordinates.
    Plane {
        /// `boundingBox` (2D, plane coordinates, cm).
        bounding_box: Rect2,
    },
    /// `ArrangeProfileOrFaceResultEnvelope`.
    ProfileOrFace {
        /// `profileOrFace`.
        profile_or_face: EntityRef,
    },
    /// `Arrange3DResultEnvelope`: the envelope box in root coordinates.
    Box3D {
        /// `boundingBox` (3D, root coordinates, cm).
        bounding_box: BoundingBlock,
    },
}

/// `ArrangeOccurrenceResult`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeOccurrenceResult {
    /// `occurrence`: the copy created, or the moved original.
    pub occurrence: OccurrencePath,
    /// Index of the `arrangeComponent` it came from.
    pub component: usize,
    /// The transform given to it.
    pub transform: Matrix4,
}

/// `ArrangeResultEnvelope`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeResultEnvelope {
    /// `name`: the browser name of the envelope node.
    pub name: String,
    /// The number of identical sheets this envelope stands for.
    pub quantity: i64,
    /// Kind-specific members.
    pub kind: ArrangeResultKind,
    /// `occurrences`: grouped by source occurrence in path order, each group in the order
    /// the solver placed its copies.
    pub occurrences: Vec<ArrangeOccurrenceResult>,
}

/// The default name of the result envelope of sheet `k` (1-based) standing for `quantity`
/// identical sheets: `Envelope<k>(Qty: <quantity>)`.
#[must_use]
pub fn envelope_name(k: usize, quantity: i64) -> String {
    format!("Envelope{k}(Qty: {quantity})")
}

/// The weight the 2D solver receives for a priority: lower weights are placed first, and
/// a filler negates its weight.
#[must_use]
pub const fn priority_weight(priority: ArrangePriority) -> i32 {
    match priority {
        ArrangePriority::VeryHigh => 100,
        ArrangePriority::High => 300,
        ArrangePriority::Medium => 500,
        ArrangePriority::Low => 700,
        ArrangePriority::VeryLow => 900,
    }
}

/// `ArrangeFeature`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeFeature {
    name: String,
    solver: ArrangeSolverType,
    create_copies: bool,
    settings_2d: Arrange2DSettings,
    components: ArrangeComponents,
    envelope: EnvelopeSpec,
    is_partial_arrange_allowed: bool,
    is_flipped: bool,
    params: Vec<ArrangeParameter>,
    rolled_back: bool,
    recompute_pending: bool,
    results: Vec<ArrangeResultEnvelope>,
    unused: Vec<usize>,
    messages: Vec<ArrangeMessage>,
    statistics: Option<String>,
    created: Vec<OccurrencePath>,
    /// The input hash of the last solve.
    signature: Option<String>,
}

/// A component handed to the 2D engine.
struct Laid2D {
    component: usize,
    area: f64,
    layout: Matrix4,
}

fn rotation_z(angle: f64) -> Matrix4 {
    Matrix4::rotation_about_unit_axis(angle, Vector3::new(0.0, 0.0, 1.0))
}

fn translation(x: f64, y: f64, z: f64) -> Matrix4 {
    Matrix4::from_translation(Vector3::new(x, y, z))
}

/// The flip of a 2D envelope of width `w`: a half turn about the envelope X axis followed
/// by a shift of `w` along Y, so the sheet rectangle maps onto itself and parts sit on the
/// other side: a point at `(x, y, z)` goes to `(x, w − y, −z)`.
fn flip(w: f64) -> Matrix4 {
    Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, w],
        [0.0, 0.0, -1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
}

/// The root-frame box of a part in mm: each extreme point scaled to mm, turned by the
/// occurrence's rotation and moved by its translation in mm.
fn root_box_mm(m: &Matrix4, points: &[Point3]) -> ([f64; 3], [f64; 3]) {
    let c = m.as_array();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        let (x, y, z) = (p.x * 10.0, p.y * 10.0, p.z * 10.0);
        for r in 0..3 {
            let row = &c[r * 4..r * 4 + 4];
            let q = ((row[0] * x + row[1] * y) + row[2] * z) + row[3] * 10.0;
            lo[r] = lo[r].min(q);
            hi[r] = hi[r].max(q);
        }
    }
    (lo, hi)
}

/// The axis-aligned minimum and maximum corners of a block.
fn block_extent(block: &BoundingBlock) -> (Point3, Point3) {
    let corners = block.corners();
    let min = corners.iter().fold(corners[0], |a, c| {
        Point3::new(a.x.min(c.x), a.y.min(c.y), a.z.min(c.z))
    });
    let max = corners.iter().fold(corners[0], |a, c| {
        Point3::new(a.x.max(c.x), a.y.max(c.y), a.z.max(c.z))
    });
    (min, max)
}

/// The value a role takes when the feature has no parameter for it.
const fn role_default(role: ArrangeParamRole) -> f64 {
    match role {
        ArrangeParamRole::Quantity => DEFAULT_SHEET_QUANTITY,
        ArrangeParamRole::GlobalQuantity => 1.0,
        ArrangeParamRole::Length | ArrangeParamRole::Width | ArrangeParamRole::Height => f64::NAN,
        _ => DEFAULT_CLEARANCE,
    }
}

impl ArrangeFeature {
    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `definition.solverType`.
    #[must_use]
    pub const fn solver_type(&self) -> ArrangeSolverType {
        self.solver
    }

    /// `definition.isCreateCopies` (read only once created).
    #[must_use]
    pub const fn is_create_copies(&self) -> bool {
        self.create_copies
    }

    /// Sets whether the timeline marker sits just before this feature (rolled back for
    /// editing). The design layer owns the marker.
    pub fn set_rolled_back(&mut self, rolled_back: bool) {
        self.rolled_back = rolled_back;
    }

    /// Whether an edit is waiting for [`ArrangeFeature::compute`].
    #[must_use]
    pub const fn is_recompute_pending(&self) -> bool {
        self.recompute_pending
    }

    fn require_rolled_back(&self) -> ApiResult<()> {
        if self.rolled_back {
            Ok(())
        } else {
            Err(ApiError::bad_call(
                "the timeline must be rolled back to just before the arrange feature",
            ))
        }
    }

    fn require_2d(&self) -> ApiResult<()> {
        if self.solver == ArrangeSolverType::Box3D {
            Err(ApiError::bad_call(
                "this member belongs to the 2D definition",
            ))
        } else {
            Ok(())
        }
    }

    /// `definition` (2D settings).
    ///
    /// # Errors
    /// Code 3 when not rolled back, or for a 3D feature.
    pub fn definition_2d(&self) -> ApiResult<Arrange2DSettings> {
        self.require_rolled_back()?;
        self.require_2d()?;
        Ok(self.settings_2d)
    }

    /// `Arrange2DDefinition.globalRotation` (set); recomputes. Every value is accepted, the
    /// global type included.
    ///
    /// # Errors
    /// Code 3 when not rolled back or for a 3D feature.
    pub fn set_global_rotation(&mut self, rotation: ArrangeRotationType) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.require_2d()?;
        self.settings_2d.global_rotation = rotation;
        self.recompute_pending = true;
        Ok(())
    }

    /// `Arrange2DDefinition.isGlobalDirectionFaceUp` (set); recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back or for a 3D feature.
    pub fn set_is_global_direction_face_up(&mut self, value: bool) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.require_2d()?;
        self.settings_2d.is_global_direction_face_up = value;
        self.recompute_pending = true;
        Ok(())
    }

    /// `Arrange2DDefinition.isPartInPartAllowed` (set); recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back or for a 3D feature.
    pub fn set_is_part_in_part_allowed(&mut self, value: bool) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.require_2d()?;
        self.settings_2d.is_part_in_part_allowed = value;
        self.recompute_pending = true;
        Ok(())
    }

    /// Every model parameter in allocation order.
    #[must_use]
    pub fn parameters(&self) -> &[ArrangeParameter] {
        &self.params
    }

    /// The first model parameter of a role; `None` when this feature has none.
    #[must_use]
    pub fn parameter(&self, role: ArrangeParamRole) -> Option<&ArrangeParameter> {
        self.params.iter().find(|p| p.role == role)
    }

    /// The model parameter of a role for one component or envelope.
    #[must_use]
    pub fn parameter_at(&self, role: ArrangeParamRole, index: usize) -> Option<&ArrangeParameter> {
        self.params
            .iter()
            .find(|p| p.role == role && p.index == index)
    }

    /// Edits the first parameter of a role (no rollback needed); the new text must evaluate
    /// in the role's unit. Value domains are not checked here: the recompute this marks
    /// checks them.
    ///
    /// # Errors
    /// Code 3 when the feature has no such parameter or the expression is refused.
    pub fn set_parameter_expression<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        role: ArrangeParamRole,
        expression: &str,
        context: &UnitContext,
        scope: &S,
    ) -> ApiResult<()> {
        let index = self
            .params
            .iter()
            .position(|p| p.role == role)
            .ok_or_else(|| ApiError::bad_call("the feature has no such parameter"))?;
        evaluate_role(role, expression, context, scope)?;
        self.params[index].expression = expression.to_owned();
        self.recompute_pending = true;
        Ok(())
    }

    /// `envelopeDefinition`.
    ///
    /// # Errors
    /// Code 3 when not rolled back.
    pub fn envelope_definition(&self) -> ApiResult<&EnvelopeSpec> {
        self.require_rolled_back()?;
        Ok(&self.envelope)
    }

    /// `ArrangeEnvelopeDefinition.isPartialArrangeAllowed`.
    ///
    /// # Errors
    /// Code 3 when not rolled back.
    pub fn is_partial_arrange_allowed(&self) -> ApiResult<bool> {
        self.require_rolled_back()?;
        Ok(self.is_partial_arrange_allowed)
    }

    /// `ArrangeEnvelopeDefinition.isPartialArrangeAllowed` (set); recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back.
    pub fn set_is_partial_arrange_allowed(&mut self, value: bool) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.is_partial_arrange_allowed = value;
        self.recompute_pending = true;
        Ok(())
    }

    /// `plane` (set) of a plane or 3D envelope definition; recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back, for an invalid plane, or on a profile/face envelope.
    pub fn set_plane(&mut self, host: &dyn ArrangeHost, value: &EntityRef) -> ApiResult<()> {
        self.require_rolled_back()?;
        if !host.is_construction_plane(value) {
            return Err(ApiError::bad_call(
                "the plane is not a valid construction plane",
            ));
        }
        match &mut self.envelope {
            EnvelopeSpec::Plane { plane } | EnvelopeSpec::Box3D { plane } => {
                *plane = value.clone();
                self.recompute_pending = true;
                Ok(())
            }
            EnvelopeSpec::ProfileOrFace { .. } => {
                Err(ApiError::bad_call("this envelope has no plane"))
            }
        }
    }

    /// `profilesAndFaces` (set) of a profile/face envelope definition; recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back, on another envelope kind, or as the input's
    /// `profilesOrFaces` setter.
    ///
    /// The new list keeps the length of the old one: extra entries are dropped.
    pub fn set_profiles_and_faces(&mut self, entities: &[EntityRef]) -> ApiResult<()> {
        self.require_rolled_back()?;
        match &mut self.envelope {
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => {
                super::input::check_profiles_or_faces(entities)?;
                let keep = profiles_and_faces.len().min(entities.len());
                *profiles_and_faces = entities[..keep].to_vec();
                self.recompute_pending = true;
                Ok(())
            }
            _ => Err(ApiError::bad_call("this envelope has no profiles or faces")),
        }
    }

    fn component_context(&self) -> ComponentContext {
        ComponentContext {
            solver: self.solver,
            create_copies: self.create_copies,
        }
    }

    /// `arrangeComponents`.
    ///
    /// # Errors
    /// Code 3 when not rolled back.
    pub fn arrange_components(&self) -> ApiResult<&ArrangeComponents> {
        self.require_rolled_back()?;
        Ok(&self.components)
    }

    /// `arrangeComponents.add` on the feature: edits it and recomputes. `None` (null) for
    /// an entry already in the arrangement.
    ///
    /// # Errors
    /// Code 3 when not rolled back, code 2 for a face on a 3D feature (it has no 2D
    /// definition), or as [`ArrangeComponents::add`].
    pub fn add_component(
        &mut self,
        host: &dyn ArrangeHost,
        part: &EntityRef,
    ) -> ApiResult<Option<usize>> {
        self.require_rolled_back()?;
        if self.solver == ArrangeSolverType::Box3D && matches!(part, EntityRef::Face(_)) {
            return Err(ApiError::internal(
                "a 3D arrangement has no 2D definition to orient a face with",
            ));
        }
        let index = self.components.add(
            host,
            self.solver,
            self.settings_2d.is_global_direction_face_up,
            part,
        )?;
        self.recompute_pending = true;
        Ok(index)
    }

    /// A component of the feature for editing; marks the feature for recompute.
    ///
    /// # Errors
    /// Code 3 when not rolled back or for an index out of range.
    pub fn component_mut(&mut self, index: usize) -> ApiResult<ArrangeComponentMut<'_>> {
        self.require_rolled_back()?;
        let ctx = self.component_context();
        let editor = self.components.item_mut(index, ctx)?;
        self.recompute_pending = true;
        Ok(editor)
    }

    /// `ArrangeComponent.deleteMe()` on the feature; recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back or for an index out of range.
    pub fn delete_component(&mut self, index: usize) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.components.delete(index)?;
        self.recompute_pending = true;
        Ok(())
    }

    /// `unusedComponents`: every component that received no placement in the last solve.
    ///
    /// # Errors
    /// Code 3 when not rolled back.
    pub fn unused_components(&self) -> ApiResult<Vec<&super::ArrangeComponent>> {
        self.require_rolled_back()?;
        Ok(self
            .unused
            .iter()
            .filter_map(|i| self.components.as_slice().get(*i))
            .collect())
    }

    /// `resultEnvelopes` (no rollback needed).
    #[must_use]
    pub fn result_envelopes(&self) -> &[ArrangeResultEnvelope] {
        &self.results
    }

    /// `ArrangeResultEnvelope.name` (set).
    ///
    /// # Errors
    /// Code 3 when the envelope no longer exists.
    pub fn set_result_envelope_name(&mut self, index: usize, name: &str) -> ApiResult<()> {
        let envelope = self
            .results
            .get_mut(index)
            .ok_or_else(|| ApiError::bad_call("the result envelope no longer exists"))?;
        envelope.name = name.to_owned();
        Ok(())
    }

    /// The messages of the last solve.
    #[must_use]
    pub fn messages(&self) -> &[ArrangeMessage] {
        &self.messages
    }

    /// The feature health the last solve leaves: error, warning or healthy; information
    /// messages do not count.
    #[must_use]
    pub fn health_state(&self) -> FeatureHealthState {
        if self.messages.iter().any(|m| m.severity == Severity::Error) {
            FeatureHealthState::ErrorFeatureHealthState
        } else if self
            .messages
            .iter()
            .any(|m| m.severity == Severity::Warning)
        {
            FeatureHealthState::WarningFeatureHealthState
        } else {
            FeatureHealthState::HealthyFeatureHealthState
        }
    }

    /// `arrangeStatistics`: the report of the last solve, empty when it produced none.
    #[must_use]
    pub fn arrange_statistics(&self) -> &str {
        self.statistics.as_deref().unwrap_or("")
    }

    fn value<S: VariableResolver + VariableValues + ?Sized>(
        &self,
        role: ArrangeParamRole,
        index: usize,
        context: &UnitContext,
        scope: &S,
    ) -> f64 {
        match self.parameter_at(role, index) {
            Some(p) => evaluate_role(role, &p.expression, context, scope).unwrap_or(f64::NAN),
            None => role_default(role),
        }
    }

    /// The parameter checks compute runs first; a failure is a feature error and nothing
    /// is solved. 2D: the global and sheet quantities a whole number above 0 or −1, the
    /// plane length and width above 0, the envelope and object spacings and the frame width 0
    /// or more. 3D: length,
    /// width and height above 0, object spacing, frame width and ceiling clearance 0 or
    /// more (the placement clearance is not checked).
    fn check_parameters<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        context: &UnitContext,
        scope: &S,
    ) -> bool {
        use ArrangeParamRole as R;
        let count_ok = |v: f64| v == -1.0 || (v > 0.0 && v.fract() == 0.0);
        let mut failures: Vec<&'static str> = Vec::new();
        let params = self.params.clone();
        for p in &params {
            let v = self.value(p.role, p.index, context, scope);
            let ok = match (self.solver, p.role) {
                (ArrangeSolverType::Box3D, R::Length | R::Width | R::Height) => {
                    v > 0.0 || {
                        failures.push(keys::INVALID_PARAMETER_NOT_POSITIVE);
                        false
                    }
                }
                (
                    ArrangeSolverType::Box3D,
                    R::ObjectSpacing | R::FrameWidth | R::CeilingClearance,
                ) => {
                    v >= 0.0 || {
                        failures.push(keys::INVALID_PARAMETER_NEGATIVE);
                        false
                    }
                }
                (ArrangeSolverType::Box3D, _) => true,
                (_, R::GlobalQuantity | R::Quantity) => {
                    count_ok(v) || {
                        failures.push(keys::INVALID_PARAMETER_COUNT);
                        false
                    }
                }
                (_, R::Length | R::Width) => {
                    v > 0.0 || {
                        failures.push(keys::INVALID_PARAMETER_NOT_POSITIVE);
                        false
                    }
                }
                (_, R::ObjectSpacing | R::FrameWidth | R::EnvelopeSpacing) => {
                    v >= 0.0 || {
                        failures.push(keys::INVALID_PARAMETER_NEGATIVE);
                        false
                    }
                }
                _ => true,
            };
            let _ = ok;
        }
        for key in &failures {
            self.messages.push(ArrangeMessage::error(key));
        }
        failures.is_empty()
    }

    /// The hash of everything a solve depends on: parameter values (the sheet quantity
    /// truncated to a whole number, the grain direction rounded to 6 digits and ignored
    /// below 1e-4), the definition, components, envelope and the parts' geometry and
    /// placement.
    fn signature<S: VariableResolver + VariableValues + ?Sized>(
        &self,
        host: &dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
    ) -> String {
        let values: Vec<u64> = self
            .params
            .iter()
            .map(|p| {
                let v = self.value(p.role, p.index, context, scope);
                let v = match p.role {
                    ArrangeParamRole::Quantity => v.trunc(),
                    ArrangeParamRole::GrainDirection => {
                        if v.abs() > 1e-4 {
                            (v * 1e6).round() / 1e6
                        } else {
                            0.0
                        }
                    }
                    _ => v,
                };
                (v + 0.0).to_bits()
            })
            .collect();
        let true_shape = self.solver == ArrangeSolverType::TrueShape2D;
        let outlines = |part: &EntityRef| {
            [true, false].map(|up| true_shape.then(|| host.part_outline(part, up)))
        };
        let geometry: Vec<String> = self
            .components
            .as_slice()
            .iter()
            .map(|c| {
                format!(
                    "{:?}{:?}{:?}{:?}{:?}",
                    host.original_transform(&c.occurrence),
                    host.part_extreme_points(&c.occurrence),
                    host.part_layout(&c.part, true),
                    host.part_layout(&c.part, false),
                    outlines(&c.part),
                )
            })
            .collect();
        let envelopes: Vec<String> = match &self.envelope {
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => profiles_and_faces
                .iter()
                .map(|e| {
                    format!(
                        "{:?}{:?}{:?}",
                        host.envelope_region(e),
                        host.envelope_loops(e),
                        host.envelope_outline(e),
                    )
                })
                .collect(),
            EnvelopeSpec::Plane { plane } | EnvelopeSpec::Box3D { plane } => {
                vec![format!("{:?}", host.plane_frame(plane))]
            }
        };
        format!(
            "{values:?}{:?}{:?}{:?}{}{}{}{geometry:?}{envelopes:?}",
            self.settings_2d,
            self.components,
            self.envelope,
            self.is_partial_arrange_allowed,
            self.is_flipped,
            self.create_copies,
        )
    }

    /// Solves the arrangement and applies it, then clears the recompute mark. When the
    /// inputs hash the same as at the last solve, that solve is kept with its copies.
    /// Otherwise copies from an earlier solve are removed, the parameters are checked, and
    /// placed parts are copied (or moved, in move mode).
    pub fn compute<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        host: &mut dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
        boxes: &mut dyn BoxPackingEngine,
        sheets: &mut dyn SheetPackingEngine,
    ) {
        self.recompute_pending = false;
        let signature = self.signature(&*host, context, scope);
        if self.signature.as_ref() == Some(&signature) {
            return;
        }
        self.signature = Some(signature);
        for path in std::mem::take(&mut self.created) {
            host.remove_copy(&path);
        }
        self.results.clear();
        self.messages.clear();
        self.statistics = None;
        self.unused = (0..self.components.count()).collect();
        if !self.check_parameters(context, scope) {
            return;
        }
        if self.components.count() == 0 {
            self.messages.push(ArrangeMessage::error(keys::NO_SHAPES));
            return;
        }
        let placements = if self.solver == ArrangeSolverType::Box3D {
            self.solve_3d(&*host, context, scope, boxes)
        } else {
            self.solve_2d(&*host, context, scope, sheets)
        };
        self.apply(host, placements);
        let placed: Vec<usize> = self
            .results
            .iter()
            .flat_map(|r| r.occurrences.iter().map(|o| o.component))
            .collect();
        self.unused = (0..self.components.count())
            .filter(|i| !placed.contains(i))
            .collect();
    }

    /// Copies or moves the placed parts and fills the result envelopes' occurrences.
    /// `placements` holds per result envelope `(component, transform)`.
    fn apply(&mut self, host: &mut dyn ArrangeHost, placements: Vec<Vec<(usize, Matrix4)>>) {
        for (envelope, placed) in self.results.iter_mut().zip(placements) {
            for (component, transform) in placed {
                let source = self.components.as_slice()[component].occurrence.clone();
                let occurrence = if self.create_copies {
                    let copy = host.create_copy(&source, &transform);
                    self.created.push(copy.clone());
                    copy
                } else {
                    host.set_transform(&source, &transform);
                    source
                };
                envelope.occurrences.push(ArrangeOccurrenceResult {
                    occurrence,
                    component,
                    transform,
                });
            }
        }
    }

    fn plane_transform<S: VariableResolver + VariableValues + ?Sized>(
        &self,
        host: &dyn ArrangeHost,
        plane: &EntityRef,
        context: &UnitContext,
        scope: &S,
    ) -> Option<Matrix4> {
        let frame = host.plane_frame(plane)?;
        let ox = self.value(ArrangeParamRole::OriginXOffset, 0, context, scope);
        let oy = self.value(ArrangeParamRole::OriginYOffset, 0, context, scope);
        Some(frame * translation(ox, oy, 0.0))
    }

    fn solve_3d<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        host: &dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
        engine: &mut dyn BoxPackingEngine,
    ) -> Vec<Vec<(usize, Matrix4)>> {
        use ArrangeParamRole as R;
        let EnvelopeSpec::Box3D { plane } = &self.envelope else {
            self.messages
                .push(ArrangeMessage::error(keys::MISSING_ENVELOPE_3D));
            return Vec::new();
        };
        let (l, w, h) = (
            self.value(R::Length, 0, context, scope),
            self.value(R::Width, 0, context, scope),
            self.value(R::Height, 0, context, scope),
        );
        let Some(envelope) = self.plane_transform(host, plane, context, scope) else {
            self.messages
                .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
            return Vec::new();
        };
        let components = self.components.as_slice().to_vec();
        // An item without a valid body is an error status that stops the whole solve.
        let mut missing = false;
        for c in &components {
            if host.part_extreme_points(&c.occurrence).is_none() {
                self.messages.push(ArrangeMessage::about(
                    keys::BODY_MISSING_3D,
                    Severity::Error,
                    &c.occurrence,
                ));
                missing = true;
            }
        }
        if missing {
            return Vec::new();
        }
        let mut parts = Vec::new();
        let mut invalid = Vec::new();
        for (item, c) in components.iter().enumerate() {
            let points = host.part_extreme_points(&c.occurrence).expect("checked");
            let (min, max) = root_box_mm(&host.original_transform(&c.occurrence), &points);
            let part = BoxPart { item, min, max };
            if engine.accepts(&part) {
                parts.push(part);
            } else {
                invalid.push(item);
            }
        }
        let params = engine_parameters(self.value(R::ObjectSpacing, 0, context, scope));
        let (region_min, region_max) = usable_region(
            l,
            w,
            h,
            self.value(R::FrameWidth, 0, context, scope),
            self.value(R::PlacementClearance, 0, context, scope),
            self.value(R::CeilingClearance, 0, context, scope),
        );
        let job = BoxPackingJob {
            parts,
            region_min,
            region_max,
            params,
        };
        let placed = if !job.parts.is_empty() && region_is_usable(region_min, region_max) {
            engine.pack(&job)
        } else {
            Vec::new()
        };
        if placed.len() < job.parts.len() && !self.is_partial_arrange_allowed {
            self.messages
                .push(ArrangeMessage::error(keys::NOT_ENOUGH_ROOM_3D));
        }
        // A part the engine refused only stays unplaced; it does not change the health.
        for item in &invalid {
            self.messages.push(ArrangeMessage::about(
                keys::BODY_INVALID_MESH_3D,
                Severity::Info,
                &components[*item].occurrence,
            ));
        }
        if placed.is_empty() && self.is_partial_arrange_allowed {
            for c in &components {
                let mut m = ArrangeMessage::about(
                    keys::ITEM_DOES_NOT_FIT_3D,
                    Severity::Error,
                    &c.occurrence,
                );
                m.detail = Some(host.display_name(&c.occurrence));
                self.messages.push(m);
            }
        }
        // Placements: translation only, T · M, then the envelope transform; grouped by
        // occurrence path.
        let mut transforms = Vec::new();
        let mut top = f64::NEG_INFINITY;
        let mut bottom = f64::INFINITY;
        let mut volume = 0.0;
        let mut placed_items: Vec<usize> = Vec::new();
        for (item, t) in &placed {
            let t_cm = translation(t[0] * 0.1, t[1] * 0.1, t[2] * 0.1);
            let m = host.original_transform(&components[*item].occurrence);
            transforms.push((*item, envelope * (t_cm * m)));
            let part = job
                .parts
                .iter()
                .find(|p| p.item == *item)
                .expect("submitted");
            bottom = bottom.min((part.min[2] + t[2]) * 0.1);
            top = top.max((part.max[2] + t[2]) * 0.1);
            if !placed_items.contains(item) {
                placed_items.push(*item);
                volume += host.part_volume(&components[*item].occurrence);
            }
        }
        transforms.sort_by(|a, b| components[a.0].occurrence.cmp(&components[b.0].occurrence));
        let build_height = (top.max(-1.0) - bottom.min(0.0)).abs();
        self.statistics = Some(statistics_3d(
            &self.name,
            &Stats3D {
                part_number: placed_items.len() as i64,
                build_height,
                volume,
                envelope_mm: [l * 10.0, w * 10.0, h * 10.0],
                total_items: components.len() as i64,
            },
        ));
        let block = BoundingBlock::axis_aligned(Point3::new(0.0, 0.0, 0.0), Point3::new(l, w, h))
            .transformed(&envelope);
        let (min, max) = block_extent(&block);
        self.results.push(ArrangeResultEnvelope {
            name: envelope_name(1, 1),
            quantity: 1,
            kind: ArrangeResultKind::Box3D {
                bounding_box: BoundingBlock::axis_aligned(min, max),
            },
            occurrences: Vec::new(),
        });
        vec![transforms]
    }

    /// The true-shape validation of the envelopes, then the rectangular one; returns false
    /// when the solve must not run.
    fn validate_2d(&mut self, host: &dyn ArrangeHost) -> bool {
        let mut ok = true;
        match &self.envelope {
            EnvelopeSpec::Plane { plane } => {
                if !host.is_construction_plane(plane) {
                    self.messages
                        .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                    ok = false;
                }
            }
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => {
                let entities = profiles_and_faces.clone();
                for e in &entities {
                    if host.is_profile(e) {
                        continue;
                    }
                    if host.is_face(e) {
                        if host.envelope_region(e).is_none() {
                            self.messages
                                .push(ArrangeMessage::error(keys::ENVELOPE_BODY_FACE));
                            ok = false;
                        }
                    } else {
                        self.messages
                            .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                        ok = false;
                    }
                }
                if self.solver == ArrangeSolverType::Rectangular2D {
                    for e in &entities {
                        let loops = host.envelope_loops(e);
                        if !is_rectangular(loops.as_deref()) {
                            self.messages
                                .push(ArrangeMessage::error(keys::ENVELOPE_INVALID_RECTANGULAR));
                            ok = false;
                        }
                    }
                }
            }
            EnvelopeSpec::Box3D { .. } => {
                self.messages
                    .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                ok = false;
            }
        }
        ok
    }

    #[allow(clippy::too_many_lines)]
    fn solve_2d<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        host: &dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
        engine: &mut dyn SheetPackingEngine,
    ) -> Vec<Vec<(usize, Matrix4)>> {
        use ArrangeParamRole as R;
        let components = self.components.as_slice().to_vec();
        // An item with no body, sketch or mesh is an error status that stops the solve.
        let mut layouts = Vec::with_capacity(components.len());
        let mut missing = false;
        for c in &components {
            let face_up = self.settings_2d.is_global_direction_face_up != c.is_direction_flipped();
            let layout = host.part_layout(&c.part, face_up);
            if layout.is_none() && !matches!(c.part, EntityRef::Face(_)) {
                self.messages.push(ArrangeMessage::about(
                    keys::NO_GEOMETRY_2D,
                    Severity::Error,
                    &c.occurrence,
                ));
                missing = true;
            }
            layouts.push(layout);
        }
        if missing {
            return Vec::new();
        }
        if !self.validate_2d(host) {
            return Vec::new();
        }
        let frame = self.value(R::FrameWidth, 0, context, scope);
        let spacing = self.value(R::ObjectSpacing, 0, context, scope);
        let clearance = self.value(R::PlacementClearance, 0, context, scope);
        // The sheets, their transforms, result kinds and rectangularity.
        let true_shape = self.solver == ArrangeSolverType::TrueShape2D;
        let mut stock = Vec::new();
        let mut sheet_frames = Vec::new();
        let mut kinds = Vec::new();
        let mut sheet_step = 0.0;
        let mut sheet_size = (0.0, 0.0);
        match &self.envelope {
            EnvelopeSpec::Plane { plane } => {
                let l = self.value(R::Length, 0, context, scope);
                let w = self.value(R::Width, 0, context, scope);
                let q = self.value(R::Quantity, 0, context, scope);
                let Some(base) = self.plane_transform(host, plane, context, scope) else {
                    self.messages
                        .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                    return Vec::new();
                };
                stock.push(SheetStock {
                    length: l,
                    width: w,
                    quantity: (q >= 0.0).then_some(q.trunc() as usize),
                    outline: Vec::new(),
                });
                let flip_m = if self.is_flipped {
                    flip(w)
                } else {
                    Matrix4::IDENTITY
                };
                sheet_frames.push((base, flip_m));
                sheet_step = l + self.value(R::EnvelopeSpacing, 0, context, scope);
                sheet_size = (l, w);
            }
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => {
                for e in profiles_and_faces {
                    let Some((l, w, m)) = host.envelope_region(e) else {
                        self.messages
                            .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                        return Vec::new();
                    };
                    let mut outline = Vec::new();
                    if true_shape {
                        outline = host.envelope_outline(e);
                    }
                    if self.is_flipped {
                        // Parts are placed on the envelope as seen from its other side.
                        for contour in &mut outline {
                            for s in contour {
                                *s = s.flipped(w);
                            }
                        }
                    }
                    stock.push(SheetStock {
                        length: l,
                        width: w,
                        quantity: Some(1),
                        outline,
                    });
                    let flip_m = if self.is_flipped {
                        flip(w)
                    } else {
                        Matrix4::IDENTITY
                    };
                    sheet_frames.push((m, flip_m));
                    let rectangular = is_rectangular(host.envelope_loops(e).as_deref());
                    kinds.push((
                        ArrangeResultKind::ProfileOrFace {
                            profile_or_face: e.clone(),
                        },
                        l * w,
                        rectangular,
                    ));
                }
            }
            EnvelopeSpec::Box3D { .. } => return Vec::new(),
        }
        let global_quantity = self.value(R::GlobalQuantity, 0, context, scope);
        let global_quantity = if global_quantity.is_finite() {
            global_quantity.trunc() as i64
        } else {
            1
        };
        let ctx = self.component_context();
        let mut laid: Vec<Laid2D> = Vec::new();
        let mut parts = Vec::new();
        let mut requested = vec![0i64; components.len()];
        for (index, c) in components.iter().enumerate() {
            let Some((length, width, layout)) = layouts[index] else {
                // A face component that is not planar cannot be laid flat.
                self.messages.push(ArrangeMessage::about(
                    keys::MISSING_FACE,
                    Severity::Error,
                    &c.occurrence,
                ));
                continue;
            };
            let may_turn = match c.effective_rotation(self.settings_2d.global_rotation) {
                ArrangeRotationType::AllRotations => [true; 3],
                ArrangeRotationType::Only90And270 => [true, false, true],
                ArrangeRotationType::Only180 => [false, true, false],
                _ => [false; 3],
            };
            let weight = priority_weight(c.priority());
            let priority = if c.is_filler() { -weight } else { weight };
            let n = match self.parameter_at(R::ComponentQuantity, index) {
                Some(_) if ctx.create_copies => self
                    .value(R::ComponentQuantity, index, context, scope)
                    .trunc() as i64,
                _ => c.copies(ctx, global_quantity),
            }
            .max(0);
            if n == 0 {
                self.messages.push(ArrangeMessage::about(
                    keys::ITEM_QUANTITY_ZERO,
                    Severity::Info,
                    &c.occurrence,
                ));
            }
            requested[index] = n;
            if n == 0 {
                continue;
            }
            let face_up = self.settings_2d.is_global_direction_face_up != c.is_direction_flipped();
            let mut outline = Vec::new();
            if true_shape {
                outline = host.part_outline(&c.part, face_up);
                if !self.settings_2d.is_part_in_part_allowed {
                    // Without its holes nothing can go inside the part.
                    outline.truncate(1);
                }
            }
            parts.push(SheetPart {
                length,
                width,
                quantity: i32::try_from(n).unwrap_or(i32::MAX),
                outline,
                angle: if true_shape { c.rotation() } else { 0.0 },
                may_turn,
                priority,
            });
            laid.push(Laid2D {
                component: index,
                area: length * width,
                layout,
            });
        }
        let grain = self.value(R::GrainDirection, 0, context, scope);
        let job = SheetPackingJob {
            sheets: stock,
            frame,
            spacing,
            grain: if grain.is_finite() { grain } else { 0.0 },
            fill_from_far_corner: self.is_flipped,
            true_shape,
            parts,
        };
        let placed = if job.parts.is_empty() || job.sheets.is_empty() {
            Vec::new()
        } else {
            match engine.pack(&job) {
                Ok(placed) => placed,
                Err(detail) => {
                    let mut message = ArrangeMessage::error(keys::NOT_ARRANGED);
                    message.detail = Some(detail);
                    self.messages.push(message);
                    return Vec::new();
                }
            }
        };
        // Group by sheet; result envelopes for the used sheets in sheet order.
        let mut used: Vec<usize> = placed.iter().map(|p| p.sheet).collect();
        used.sort_unstable();
        used.dedup();
        let mut placements = Vec::new();
        let mut placed_count = vec![0i64; components.len()];
        let mut placed_area = 0.0;
        let mut sheet_area_total = 0.0;
        let mut per_envelope = Vec::new();
        let mut all_rectangular = true;
        for (n, sheet) in used.iter().enumerate() {
            let (sheet_frame, kind, area, rectangular) = match &self.envelope {
                EnvelopeSpec::Plane { .. } => {
                    let step = sheet_step * *sheet as f64;
                    let ox = self.value(R::OriginXOffset, 0, context, scope);
                    let oy = self.value(R::OriginYOffset, 0, context, scope);
                    let (base, flip_m) = sheet_frames[0];
                    (
                        base * translation(step, 0.0, 0.0) * flip_m,
                        ArrangeResultKind::Plane {
                            bounding_box: Rect2 {
                                x: ox + step,
                                y: oy,
                                length: sheet_size.0,
                                width: sheet_size.1,
                            },
                        },
                        sheet_size.0 * sheet_size.1,
                        true,
                    )
                }
                _ => {
                    let (m, flip_m) = sheet_frames[*sheet];
                    (
                        m * flip_m,
                        kinds[*sheet].0.clone(),
                        kinds[*sheet].1,
                        kinds[*sheet].2,
                    )
                }
            };
            all_rectangular &= rectangular;
            sheet_area_total += area;
            let mut on_sheet: Vec<_> = placed.iter().filter(|p| p.sheet == *sheet).collect();
            on_sheet.sort_by(|a, b| {
                components[laid[a.part].component]
                    .occurrence
                    .cmp(&components[laid[b.part].component].occurrence)
            });
            let mut transforms = Vec::new();
            let mut envelope_area = 0.0;
            let mut arranged = 0i64;
            let mut fillers = 0i64;
            for p in on_sheet {
                let copy = &laid[p.part];
                let m = host.original_transform(&components[copy.component].occurrence);
                let t = sheet_frame
                    * translation(p.x, p.y, clearance)
                    * rotation_z(p.turn)
                    * copy.layout
                    * m;
                transforms.push((copy.component, t));
                placed_count[copy.component] += 1;
                placed_area += copy.area;
                envelope_area += copy.area;
                arranged += 1;
                if components[copy.component].is_filler() {
                    fillers += 1;
                }
            }
            let name = envelope_name(n + 1, 1);
            per_envelope.push(Envelope2DStats {
                name: name.clone(),
                envelope_area: area,
                quantity: 1,
                actual_efficiency: if area > 0.0 {
                    envelope_area / area
                } else {
                    0.0
                },
                components_arranged: arranged,
                filler_components_arranged: fillers,
                remnants: rectangular.then_some((0.0, 0, 0.0)),
            });
            self.results.push(ArrangeResultEnvelope {
                name,
                quantity: 1,
                kind,
                occurrences: Vec::new(),
            });
            placements.push(transforms);
        }
        let total: i64 = requested.iter().sum();
        let arranged: i64 = placed_count.iter().sum();
        if arranged == 0 && total > 0 {
            self.messages
                .push(ArrangeMessage::error(keys::NOT_ARRANGED));
        } else if arranged < total && !self.is_partial_arrange_allowed {
            self.messages.push(ArrangeMessage::error(keys::NO_ROOM));
        }
        let efficiency = if sheet_area_total > 0.0 {
            placed_area / sheet_area_total
        } else {
            0.0
        };
        let fillers: i64 = per_envelope
            .iter()
            .map(|e| e.filler_components_arranged)
            .sum();
        self.statistics = Some(statistics_2d(
            &self.name,
            self.solver,
            &Stats2D {
                actual_efficiency: efficiency,
                envelopes_used: used.len() as i64,
                components_arranged: arranged,
                components_unarranged: total - arranged,
                number_of_components: total,
                left_area: sheet_area_total - placed_area,
                filler_components_arranged: fillers,
                remnants: all_rectangular.then_some((0.0, 0, 0.0)),
            },
            &per_envelope,
        ));
        placements
    }
}

/// `ArrangeFeatures`: the arrange features of a design. The name counter is shared by every
/// solver type and a number is never reused.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ArrangeFeatures {
    features: Vec<ArrangeFeature>,
    next_number: u64,
}

impl ArrangeFeatures {
    /// `createInput(solverType)`.
    #[must_use]
    pub fn create_input(&self, solver: ArrangeSolverType) -> ArrangeFeatureInput {
        ArrangeFeatureInput::new(solver)
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.features.len()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> ApiResult<&ArrangeFeature> {
        self.features
            .get(index)
            .ok_or_else(|| ApiError::bad_call("arrange feature index out of range"))
    }

    /// A feature for editing.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item_mut(&mut self, index: usize) -> ApiResult<&mut ArrangeFeature> {
        self.features
            .get_mut(index)
            .ok_or_else(|| ApiError::bad_call("arrange feature index out of range"))
    }

    /// `itemByName(name)`: `None` when no feature has the name.
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn item_by_name(&self, name: &str) -> ApiResult<Option<&ArrangeFeature>> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the name is empty"));
        }
        Ok(self.features.iter().find(|f| f.name == name))
    }

    /// `add(input)`: creates the model parameters in the reference allocation order, names
    /// the feature `Arrange<n>`, solves and applies the arrangement. Returns the new
    /// feature's index.
    ///
    /// Parameter order. 2D: the global quantity; per component, its own quantity (only
    /// when it is not −1), its angle and its priority weight; per envelope, for a plane
    /// envelope the origin X and Y offsets, length, width, envelope spacing, sheet quantity
    /// and grain direction, for each profile or face the origin X and Y offsets and grain
    /// direction; then object spacing, frame width and placement clearance. 3D: origin X
    /// and Y offsets, length, width, height, object spacing, frame width, ceiling clearance
    /// and placement clearance. Unset values are created at their defaults (0, one sheet).
    /// Value domains are checked by compute, as feature errors.
    ///
    /// # Errors
    /// Code 3 when the arrangement has no envelope its solver uses or no component (the
    /// compute error is the reason), or a value does not evaluate in its unit.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    pub fn add<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        input: &ArrangeFeatureInput,
        host: &mut dyn ArrangeHost,
        names: &mut dyn ParameterNames,
        context: &UnitContext,
        scope: &S,
        boxes: &mut dyn BoxPackingEngine,
        sheets: &mut dyn SheetPackingEngine,
    ) -> ApiResult<usize> {
        use ArrangeParamRole as R;
        use cw_features::ValueInput;
        let envelope = input
            .current_envelope()
            .ok_or_else(|| ApiError::bad_call("the arrangement has no envelope"))?;
        if input.arrange_components().count() == 0 {
            return Err(ApiError::bad_call("the arrangement has no components"));
        }
        let solver = input.solver_type();
        let definition = input.definition();
        let or_default = |v: Option<&ValueInput>, d: f64| v.cloned().unwrap_or(ValueInput::Real(d));
        let mut values: Vec<(R, usize, ValueInput)> = Vec::new();
        let spec = match envelope.kind() {
            EnvelopeInputKind::Plane {
                plane,
                length,
                width,
                origin_x_offset,
                origin_y_offset,
                quantity,
                envelope_spacing,
            } => {
                values.push((R::GlobalQuantity, 0, definition.global_quantity()?.clone()));
                push_component_values(&mut values, input);
                values.extend([
                    (
                        R::OriginXOffset,
                        0,
                        or_default(origin_x_offset.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::OriginYOffset,
                        0,
                        or_default(origin_y_offset.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (R::Length, 0, or_default(length.as_ref(), f64::NAN)),
                    (R::Width, 0, or_default(width.as_ref(), f64::NAN)),
                    (
                        R::EnvelopeSpacing,
                        0,
                        or_default(envelope_spacing.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::Quantity,
                        0,
                        or_default(quantity.as_ref(), DEFAULT_SHEET_QUANTITY),
                    ),
                    (R::GrainDirection, 0, definition.grain_direction()?.clone()),
                ]);
                EnvelopeSpec::Plane {
                    plane: plane.clone(),
                }
            }
            EnvelopeInputKind::ProfileOrFace { profiles_or_faces } => {
                values.push((R::GlobalQuantity, 0, definition.global_quantity()?.clone()));
                push_component_values(&mut values, input);
                for index in 0..profiles_or_faces.len() {
                    values.extend([
                        (R::OriginXOffset, index, ValueInput::Real(DEFAULT_CLEARANCE)),
                        (R::OriginYOffset, index, ValueInput::Real(DEFAULT_CLEARANCE)),
                        (
                            R::GrainDirection,
                            index,
                            definition.grain_direction()?.clone(),
                        ),
                    ]);
                }
                EnvelopeSpec::ProfileOrFace {
                    profiles_and_faces: profiles_or_faces.clone(),
                }
            }
            EnvelopeInputKind::Box3D {
                plane,
                length,
                width,
                height,
                origin_x_offset,
                origin_y_offset,
                ceiling_clearance,
            } => {
                values.extend([
                    (
                        R::OriginXOffset,
                        0,
                        or_default(origin_x_offset.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::OriginYOffset,
                        0,
                        or_default(origin_y_offset.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (R::Length, 0, or_default(length.as_ref(), f64::NAN)),
                    (R::Width, 0, or_default(width.as_ref(), f64::NAN)),
                    (R::Height, 0, or_default(height.as_ref(), f64::NAN)),
                    (
                        R::ObjectSpacing,
                        0,
                        or_default(envelope.object_spacing(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::FrameWidth,
                        0,
                        or_default(envelope.frame_width(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::CeilingClearance,
                        0,
                        or_default(ceiling_clearance.as_ref(), DEFAULT_CLEARANCE),
                    ),
                    (
                        R::PlacementClearance,
                        0,
                        or_default(envelope.placement_clearance(), DEFAULT_CLEARANCE),
                    ),
                ]);
                EnvelopeSpec::Box3D {
                    plane: plane.clone(),
                }
            }
        };
        if solver != ArrangeSolverType::Box3D {
            values.extend([
                (
                    R::ObjectSpacing,
                    0,
                    or_default(envelope.object_spacing(), DEFAULT_CLEARANCE),
                ),
                (
                    R::FrameWidth,
                    0,
                    or_default(envelope.frame_width(), DEFAULT_CLEARANCE),
                ),
                (
                    R::PlacementClearance,
                    0,
                    or_default(envelope.placement_clearance(), DEFAULT_CLEARANCE),
                ),
            ]);
        }
        let mut expressions = Vec::with_capacity(values.len());
        for (role, index, value) in &values {
            let expression = value_expression(*role, value);
            evaluate_role(*role, &expression, context, scope)?;
            expressions.push((*role, *index, expression));
        }
        let params = expressions
            .into_iter()
            .map(|(role, index, expression)| ArrangeParameter {
                name: names.next_name(),
                role,
                index,
                expression,
            })
            .collect();
        self.next_number += 1;
        let mut feature = ArrangeFeature {
            name: format!("Arrange{}", self.next_number),
            solver,
            create_copies: definition.is_create_copies(),
            settings_2d: Arrange2DSettings {
                global_rotation: if solver == ArrangeSolverType::Box3D {
                    ArrangeRotationType::AllRotations
                } else {
                    definition.global_rotation()?
                },
                is_global_direction_face_up: solver == ArrangeSolverType::Box3D
                    || definition.is_global_direction_face_up()?,
                is_part_in_part_allowed: solver == ArrangeSolverType::Box3D
                    || definition.is_part_in_part_allowed()?,
            },
            components: input.arrange_components().clone(),
            envelope: spec,
            is_partial_arrange_allowed: envelope.is_partial_arrange_allowed(),
            is_flipped: envelope.is_flipped().unwrap_or(false),
            params,
            rolled_back: false,
            recompute_pending: false,
            results: Vec::new(),
            unused: Vec::new(),
            messages: Vec::new(),
            statistics: None,
            created: Vec::new(),
            signature: None,
        };
        feature.compute(host, context, scope, boxes, sheets);
        self.features.push(feature);
        Ok(self.features.len() - 1)
    }
}

/// The per-component parameters of a 2D arrangement: its own quantity (when not −1), its
/// angle and its priority weight (negated for a filler).
fn push_component_values(
    values: &mut Vec<(ArrangeParamRole, usize, cw_features::ValueInput)>,
    input: &ArrangeFeatureInput,
) {
    use cw_features::ValueInput;
    for (index, c) in input.arrange_components().as_slice().iter().enumerate() {
        if c.quantity() != -1 {
            values.push((
                ArrangeParamRole::ComponentQuantity,
                index,
                ValueInput::Real(f64::from(c.quantity())),
            ));
        }
        values.push((
            ArrangeParamRole::ComponentAngle,
            index,
            ValueInput::Real(c.rotation()),
        ));
        let weight = priority_weight(c.priority());
        values.push((
            ArrangeParamRole::ComponentPriority,
            index,
            ValueInput::Real(f64::from(if c.is_filler() { -weight } else { weight })),
        ));
    }
}
