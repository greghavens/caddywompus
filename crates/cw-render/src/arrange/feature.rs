//! The arrange feature record, its collection and the solve.
//!
//! `ArrangeFeatures.add` turns an input into a feature: every value becomes a model
//! parameter (names from the design's allocator), the solver runs, and occurrences are
//! copied or moved. Solve problems are not API failures: they are recorded as keyed
//! messages that drive the feature's health, as the reference solvers report them.
//! Editing a definition, envelope, component or parameter marks the feature for recompute;
//! the design layer calls [`ArrangeFeature::compute`] when it recomputes the timeline.

use cw_expr::{VariableResolver, VariableValues};
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::UnitContext;

use super::input::{
    ArrangeComponentMut, ArrangeComponents, ArrangeFeatureInput, ComponentContext,
    EnvelopeInputKind,
};
use super::report::{Stats2D, Stats3D, statistics_2d, statistics_3d};
use super::solver::{
    BoxPackingEngine, BoxPackingJob, BoxPart, Rect2, SheetPackingEngine, SheetPackingJob,
    SheetPart, engine_parameters, is_rectangular, keys, region_is_usable, usable_region,
};
use super::{
    ArrangeHost, ArrangeParamRole, ArrangeParameter, ParameterNames, evaluate_role,
    value_expression,
};
use crate::enums::{ArrangeRotationType, ArrangeSolverType, FeatureHealthState};
use crate::error::{ApiError, ApiResult};
use crate::host::{BoundingBlock, EntityRef, OccurrencePath};

/// How serious a solve message is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// The feature is in error.
    Error,
    /// The feature computed with a warning.
    Warning,
}

/// One message of a solve: an error-table key, optionally tied to an occurrence and with
/// a detail (the item name for messages that name one).
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeMessage {
    /// The key.
    pub key: &'static str,
    /// Error or warning.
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
    /// Kind-specific members.
    pub kind: ArrangeResultKind,
    /// `occurrences`, in component order (`UNCERTAIN.md` U-ARR-19).
    pub occurrences: Vec<ArrangeOccurrenceResult>,
}

/// The default name of the n-th result envelope (1-based, `UNCERTAIN.md` U-RND-ARR-NAME).
#[must_use]
pub fn envelope_name(n: usize) -> String {
    format!("Envelope {n}")
}

/// `ArrangeFeature`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeFeature {
    name: String,
    solver: ArrangeSolverType,
    advanced: bool,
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
}

/// A copy of one component waiting to be placed.
struct Copy2D {
    component: usize,
    length: f64,
    width: f64,
    layout: Matrix4,
    rotation: f64,
}

fn rotation_z(angle: f64) -> Matrix4 {
    Matrix4::rotation_about_unit_axis(angle, Vector3::new(0.0, 0.0, 1.0))
}

fn translation(x: f64, y: f64, z: f64) -> Matrix4 {
    Matrix4::from_translation(Vector3::new(x, y, z))
}

/// The flip of a 2D envelope: a half turn about the envelope X axis, so parts sit on the
/// other side (`UNCERTAIN.md` U-ARR-4 for the axis).
fn flip() -> Matrix4 {
    Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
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

/// The bounds of a `length × width` footprint turned by `angle` about its minimum corner:
/// `(min x, min y, extent x, extent y)`.
fn turned_bounds(length: f64, width: f64, angle: f64) -> (f64, f64, f64, f64) {
    let (s, c) = angle.sin_cos();
    let corners = [(0.0, 0.0), (length, 0.0), (0.0, width), (length, width)];
    let xs = corners.map(|(x, y)| x * c - y * s);
    let ys = corners.map(|(x, y)| x * s + y * c);
    let min_x = xs.iter().copied().fold(f64::INFINITY, f64::min);
    let max_x = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_y = ys.iter().copied().fold(f64::INFINITY, f64::min);
    let max_y = ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (min_x, min_y, max_x - min_x, max_y - min_y)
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

    /// `Arrange2DDefinition.globalRotation` (set); recomputes. The global type itself is
    /// refused as on the input (`UNCERTAIN.md` U-ARR-3).
    ///
    /// # Errors
    /// Code 3 when not rolled back, for a 3D feature, or for the global type.
    pub fn set_global_rotation(&mut self, rotation: ArrangeRotationType) -> ApiResult<()> {
        self.require_rolled_back()?;
        self.require_2d()?;
        if rotation == ArrangeRotationType::Global {
            return Err(ApiError::bad_call(
                "the global rotation cannot refer to itself",
            ));
        }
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

    /// The model parameter of a role; `None` when this feature has none
    /// (`Arrange2DDefinition.grainDirection` is null for the rectangular solver).
    #[must_use]
    pub fn parameter(&self, role: ArrangeParamRole) -> Option<&ArrangeParameter> {
        self.params.iter().find(|p| p.role == role)
    }

    /// Edits a parameter expression (no rollback needed); the new text must evaluate in the
    /// role's unit, and counts must stay whole (the sheet quantity −1 or at least 1, the
    /// global quantity at least 1). Marks the feature for recompute.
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
        let value = evaluate_role(role, expression, context, scope)?;
        check_domain(role, value)?;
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
    pub fn set_profiles_and_faces(
        &mut self,
        host: &dyn ArrangeHost,
        entities: &[EntityRef],
    ) -> ApiResult<()> {
        self.require_rolled_back()?;
        let advanced = self.advanced;
        match &mut self.envelope {
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => {
                if entities.is_empty() {
                    return Err(ApiError::bad_call("no profile or face was given"));
                }
                if entities.len() > 1 && !advanced {
                    return Err(ApiError::bad_call(
                        "more than one envelope needs advanced arrange",
                    ));
                }
                if entities
                    .iter()
                    .any(|e| !(host.is_profile(e) || host.is_planar_face(e)))
                {
                    return Err(ApiError::bad_call(
                        "every envelope must be a profile or a planar face",
                    ));
                }
                *profiles_and_faces = entities.to_vec();
                self.recompute_pending = true;
                Ok(())
            }
            _ => Err(ApiError::bad_call("this envelope has no profiles or faces")),
        }
    }

    fn component_context(&self) -> ComponentContext {
        ComponentContext {
            solver: self.solver,
            advanced: self.advanced,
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

    /// `arrangeComponents.add` on the feature: edits it and recomputes.
    ///
    /// # Errors
    /// Code 3 when not rolled back, or as [`ArrangeComponents::add`].
    pub fn add_component(&mut self, host: &dyn ArrangeHost, part: &EntityRef) -> ApiResult<usize> {
        self.require_rolled_back()?;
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

    /// `unusedComponents`: indices of the components with at least one requested copy left
    /// unplaced, including those with no usable geometry (`UNCERTAIN.md` U-ARR-17).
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

    /// The feature health the last solve leaves: error, warning or healthy.
    #[must_use]
    pub fn health_state(&self) -> FeatureHealthState {
        if self.messages.iter().any(|m| m.severity == Severity::Error) {
            FeatureHealthState::ErrorFeatureHealthState
        } else if self.messages.is_empty() {
            FeatureHealthState::HealthyFeatureHealthState
        } else {
            FeatureHealthState::WarningFeatureHealthState
        }
    }

    /// `arrangeStatistics`.
    ///
    /// # Errors
    /// Code 2 when the last solve produced no report (it stopped at validation).
    pub fn arrange_statistics(&self) -> ApiResult<&str> {
        self.statistics
            .as_deref()
            .ok_or_else(|| ApiError::internal("the arrangement has no report"))
    }

    fn value<S: VariableResolver + VariableValues + ?Sized>(
        &self,
        role: ArrangeParamRole,
        context: &UnitContext,
        scope: &S,
    ) -> f64 {
        self.parameter(role)
            .and_then(|p| evaluate_role(role, &p.expression, context, scope).ok())
            .unwrap_or(f64::NAN)
    }

    /// Solves the arrangement and applies it: copies from an earlier solve are removed, then
    /// placed parts are copied (or moved, in move mode). Clears the recompute mark.
    pub fn compute<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        host: &mut dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
        boxes: &mut dyn BoxPackingEngine,
        sheets: &mut dyn SheetPackingEngine,
    ) {
        for path in std::mem::take(&mut self.created) {
            host.remove_copy(&path);
        }
        self.results.clear();
        self.unused.clear();
        self.messages.clear();
        self.statistics = None;
        self.recompute_pending = false;
        let placements = if self.solver == ArrangeSolverType::Box3D {
            self.solve_3d(&*host, context, scope, boxes)
        } else {
            self.solve_2d(&*host, context, scope, sheets)
        };
        self.apply(host, placements);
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
        let ox = self.value(ArrangeParamRole::OriginXOffset, context, scope);
        let oy = self.value(ArrangeParamRole::OriginYOffset, context, scope);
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
            self.value(R::Length, context, scope),
            self.value(R::Width, context, scope),
            self.value(R::Height, context, scope),
        );
        if l.is_nan() || w.is_nan() || h.is_nan() {
            self.messages
                .push(ArrangeMessage::error(keys::ENVELOPE_LEN_WIDTH));
            return Vec::new();
        }
        let Some(envelope) = self.plane_transform(host, plane, context, scope) else {
            self.messages
                .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
            return Vec::new();
        };
        let components = self.components.as_slice().to_vec();
        // Items without a valid body are reported but do not stop the solve.
        let mut parts = Vec::new();
        let mut invalid = Vec::new();
        for (item, c) in components.iter().enumerate() {
            match host.part_box(&c.occurrence) {
                None => {
                    self.messages.push(ArrangeMessage::about(
                        keys::BODY_MISSING_3D,
                        Severity::Warning,
                        &c.occurrence,
                    ));
                }
                Some(b) => {
                    let (lo, hi) = block_extent(&b);
                    let part = BoxPart {
                        item,
                        min: [lo.x * 10.0, lo.y * 10.0, lo.z * 10.0],
                        max: [hi.x * 10.0, hi.y * 10.0, hi.z * 10.0],
                    };
                    if engine.accepts(&part) {
                        parts.push(part);
                    } else {
                        invalid.push(item);
                    }
                }
            }
        }
        let params = engine_parameters(self.value(R::ObjectSpacing, context, scope));
        let (region_min, region_max) = usable_region(
            l,
            w,
            h,
            self.value(R::FrameWidth, context, scope),
            self.value(R::PlacementClearance, context, scope),
            self.value(R::CeilingClearance, context, scope),
        );
        let job = BoxPackingJob {
            parts,
            region_min,
            region_max,
            params,
        };
        let mut placed = if !job.parts.is_empty() && region_is_usable(region_min, region_max) {
            engine.pack(&job)
        } else {
            Vec::new()
        };
        placed.sort_by_key(|(item, _)| *item);
        placed.dedup_by_key(|(item, _)| *item);
        if placed.len() < job.parts.len() && !self.is_partial_arrange_allowed {
            self.messages
                .push(ArrangeMessage::error(keys::NOT_ENOUGH_ROOM_3D));
        }
        for item in &invalid {
            self.messages.push(ArrangeMessage::about(
                keys::BODY_INVALID_MESH_3D,
                Severity::Warning,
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
        // Placements: translation only, T · M, then the envelope transform.
        let mut transforms = Vec::new();
        let mut z_range = (f64::INFINITY, f64::NEG_INFINITY);
        let mut volume = 0.0;
        for (item, t) in &placed {
            let t_cm = translation(t[0] * 0.1, t[1] * 0.1, t[2] * 0.1);
            let m = host.original_transform(&components[*item].occurrence);
            transforms.push((*item, envelope * (t_cm * m)));
            let part = job
                .parts
                .iter()
                .find(|p| p.item == *item)
                .expect("submitted");
            z_range.0 = z_range.0.min((part.min[2] + t[2]) * 0.1);
            z_range.1 = z_range.1.max((part.max[2] + t[2]) * 0.1);
            volume += host.part_volume(&components[*item].occurrence);
        }
        self.unused = (0..components.len())
            .filter(|i| !placed.iter().any(|(item, _)| item == i))
            .collect();
        let build_height = if placed.is_empty() {
            0.0
        } else {
            (z_range.1 - z_range.0).abs()
        };
        self.statistics = Some(statistics_3d(&Stats3D {
            part_number: placed.len() as i64,
            build_height,
            volume,
            envelope_mm: [l * 10.0, w * 10.0, h * 10.0],
            total_items: components.len() as i64,
        }));
        let block = BoundingBlock::axis_aligned(Point3::new(0.0, 0.0, 0.0), Point3::new(l, w, h))
            .transformed(&envelope);
        let (min, max) = block_extent(&block);
        self.results.push(ArrangeResultEnvelope {
            name: envelope_name(1),
            kind: ArrangeResultKind::Box3D {
                bounding_box: BoundingBlock::axis_aligned(min, max),
            },
            occurrences: Vec::new(),
        });
        vec![transforms]
    }

    /// The true-shape validation of the envelopes, then the rectangular one; returns false
    /// when the solve must not run.
    fn validate_2d<S: VariableResolver + VariableValues + ?Sized>(
        &mut self,
        host: &dyn ArrangeHost,
        context: &UnitContext,
        scope: &S,
    ) -> bool {
        let mut ok = true;
        match &self.envelope {
            EnvelopeSpec::Plane { plane } => {
                let l = self.value(ArrangeParamRole::Length, context, scope);
                let w = self.value(ArrangeParamRole::Width, context, scope);
                if l.is_nan() || w.is_nan() {
                    self.messages
                        .push(ArrangeMessage::error(keys::ENVELOPE_LEN_WIDTH));
                    ok = false;
                } else if !host.is_construction_plane(plane) {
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
        if !self.validate_2d(host, context, scope) {
            return Vec::new();
        }
        let frame = self.value(R::FrameWidth, context, scope);
        let spacing = self.value(R::ObjectSpacing, context, scope);
        let clearance = self.value(R::PlacementClearance, context, scope);
        let flip_m = if self.is_flipped {
            flip()
        } else {
            Matrix4::IDENTITY
        };
        // The sheets: usable rectangles, their transforms and result kinds.
        let mut sheet_areas = Vec::new();
        let mut sheet_frames = Vec::new();
        let mut kinds = Vec::new();
        let mut repeat_last = false;
        let mut sheet_step = 0.0;
        let mut sheet_size = (0.0, 0.0);
        match &self.envelope {
            EnvelopeSpec::Plane { plane } => {
                let l = self.value(R::Length, context, scope);
                let w = self.value(R::Width, context, scope);
                let q = self.value(R::Quantity, context, scope);
                let Some(base) = self.plane_transform(host, plane, context, scope) else {
                    self.messages
                        .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                    return Vec::new();
                };
                let area = Rect2 {
                    x: frame,
                    y: frame,
                    length: l - 2.0 * frame,
                    width: w - 2.0 * frame,
                };
                let count = if q < 0.0 {
                    repeat_last = true;
                    1
                } else {
                    q as usize
                };
                sheet_areas = vec![area; count];
                sheet_frames.push(base * flip_m);
                sheet_step = l + self.value(R::EnvelopeSpacing, context, scope);
                sheet_size = (l, w);
            }
            EnvelopeSpec::ProfileOrFace { profiles_and_faces } => {
                for e in profiles_and_faces {
                    let Some((l, w, m)) = host.envelope_region(e) else {
                        self.messages
                            .push(ArrangeMessage::error(keys::ENVELOPE_TYPE_INVALID));
                        return Vec::new();
                    };
                    sheet_areas.push(Rect2 {
                        x: frame,
                        y: frame,
                        length: l - 2.0 * frame,
                        width: w - 2.0 * frame,
                    });
                    sheet_frames.push(m * flip_m);
                    kinds.push((
                        ArrangeResultKind::ProfileOrFace {
                            profile_or_face: e.clone(),
                        },
                        l * w,
                    ));
                }
            }
            EnvelopeSpec::Box3D { .. } => return Vec::new(),
        }
        let global_quantity = self.value(R::GlobalQuantity, context, scope);
        let global_quantity = if global_quantity.is_finite() {
            global_quantity as i64
        } else {
            1
        };
        let ctx = self.component_context();
        let components = self.components.as_slice().to_vec();
        let mut copies: Vec<Copy2D> = Vec::new();
        let mut parts = Vec::new();
        let mut requested = vec![0i64; components.len()];
        for (index, c) in components.iter().enumerate() {
            let face_up = self.settings_2d.is_global_direction_face_up != c.is_direction_flipped();
            let Some((length, width, layout)) = host.part_layout(&c.part, face_up) else {
                self.messages.push(ArrangeMessage::about(
                    keys::NO_GEOMETRY_2D,
                    Severity::Warning,
                    &c.occurrence,
                ));
                requested[index] = 1;
                continue;
            };
            let rotation = if self.solver == ArrangeSolverType::TrueShape2D {
                c.rotation()
            } else {
                0.0
            };
            let (_, _, rl, rw) = turned_bounds(length, width, rotation);
            let may_turn = matches!(
                c.effective_rotation(self.settings_2d.global_rotation),
                ArrangeRotationType::AllRotations | ArrangeRotationType::Only90And270
            );
            let priority = if c.is_filler() {
                -1
            } else {
                c.priority().value()
            };
            let n = c.copies(ctx, global_quantity).max(0);
            requested[index] = n;
            for _ in 0..n {
                parts.push(SheetPart {
                    item: copies.len(),
                    length: rl,
                    width: rw,
                    may_turn,
                    priority,
                });
                copies.push(Copy2D {
                    component: index,
                    length,
                    width,
                    layout,
                    rotation,
                });
            }
        }
        let job = SheetPackingJob {
            sheets: sheet_areas,
            repeat_last,
            spacing,
            parts,
        };
        let placed = if job.parts.is_empty() || job.sheets.is_empty() {
            Vec::new()
        } else {
            engine.pack(&job)
        };
        // Group by sheet; result envelopes for the used sheets in sheet order.
        let mut used: Vec<usize> = placed.iter().map(|p| p.sheet).collect();
        used.sort_unstable();
        used.dedup();
        let mut placements = Vec::new();
        let mut placed_count = vec![0i64; components.len()];
        let mut placed_area = 0.0;
        let mut sheet_area_total = 0.0;
        for (n, sheet) in used.iter().enumerate() {
            let (sheet_frame, kind, area) = match &self.envelope {
                EnvelopeSpec::Plane { .. } => {
                    let step = sheet_step * *sheet as f64;
                    let ox = self.value(R::OriginXOffset, context, scope);
                    let oy = self.value(R::OriginYOffset, context, scope);
                    (
                        sheet_frames[0] * translation(step, 0.0, 0.0),
                        ArrangeResultKind::Plane {
                            bounding_box: Rect2 {
                                x: ox + step,
                                y: oy,
                                length: sheet_size.0,
                                width: sheet_size.1,
                            },
                        },
                        sheet_size.0 * sheet_size.1,
                    )
                }
                _ => (
                    sheet_frames[*sheet],
                    kinds[*sheet].0.clone(),
                    kinds[*sheet].1,
                ),
            };
            sheet_area_total += area;
            let mut on_sheet: Vec<_> = placed.iter().filter(|p| p.sheet == *sheet).collect();
            on_sheet.sort_by_key(|p| p.item);
            let mut transforms = Vec::new();
            for p in on_sheet {
                let copy = &copies[p.item];
                let angle = copy.rotation
                    + if p.turned {
                        std::f64::consts::FRAC_PI_2
                    } else {
                        0.0
                    };
                let (min_x, min_y, _, _) = turned_bounds(copy.length, copy.width, angle);
                let m = host.original_transform(&components[copy.component].occurrence);
                let t = sheet_frame
                    * translation(p.x - min_x, p.y - min_y, clearance)
                    * rotation_z(angle)
                    * copy.layout
                    * m;
                transforms.push((copy.component, t));
                placed_count[copy.component] += 1;
                placed_area += copy.length * copy.width;
            }
            self.results.push(ArrangeResultEnvelope {
                name: envelope_name(n + 1),
                kind,
                occurrences: Vec::new(),
            });
            placements.push(transforms);
        }
        let total: i64 = requested.iter().sum();
        let arranged: i64 = placed_count.iter().sum();
        self.unused = (0..components.len())
            .filter(|i| placed_count[*i] < requested[*i])
            .collect();
        if arranged == 0 && total > 0 {
            self.messages
                .push(ArrangeMessage::error(keys::NOT_ARRANGED));
        } else if arranged < total && !self.is_partial_arrange_allowed {
            self.messages.push(ArrangeMessage::error(keys::NO_ROOM));
        }
        let efficiency = if sheet_area_total > 0.0 {
            placed_area / sheet_area_total * 100.0
        } else {
            0.0
        };
        let names: Vec<String> = self.results.iter().map(|r| r.name.clone()).collect();
        self.statistics = Some(statistics_2d(
            &self.name,
            self.solver,
            &Stats2D {
                actual_efficiency_percent: efficiency,
                envelopes_used: used.len() as i64,
                components_arranged: arranged,
                components_unarranged: total - arranged,
                number_of_components: total,
                left_area: sheet_area_total - placed_area,
            },
            &names,
        ));
        placements
    }
}

/// The value domains enforced when a feature is created or a parameter edited
/// (`UNCERTAIN.md` U-ARR-18): the global quantity at least 1, the sheet quantity −1 or at
/// least 1. Lengths and spacings are not range-checked; a NaN envelope size is reported by
/// the solve.
fn check_domain(role: ArrangeParamRole, value: f64) -> ApiResult<()> {
    match role {
        ArrangeParamRole::GlobalQuantity if !(value >= 1.0) => {
            Err(ApiError::bad_call("the global quantity must be at least 1"))
        }
        ArrangeParamRole::Quantity if !(value == -1.0 || value >= 1.0) => Err(ApiError::bad_call(
            "the sheet quantity must be -1 (unlimited) or at least 1",
        )),
        _ => Ok(()),
    }
}

/// `ArrangeFeatures`: the arrange features of a component.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ArrangeFeatures {
    features: Vec<ArrangeFeature>,
    next_number: u64,
}

impl ArrangeFeatures {
    /// `createInput(solverType)`; `advanced` is the local advanced-arrange switch.
    #[must_use]
    pub fn create_input(&self, solver: ArrangeSolverType, advanced: bool) -> ArrangeFeatureInput {
        ArrangeFeatureInput::new(solver, advanced)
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

    /// `add(input)`: validates the input, creates the model parameters (each value checked
    /// first, so a refused input allocates no names), names the feature `Arrange<n>`, solves
    /// and applies the arrangement. Returns the new feature's index.
    ///
    /// # Errors
    /// Code 3 when the input has no envelope or no component (`UNCERTAIN.md` U-ARR-2), a
    /// value does not evaluate in its unit, or a count is outside its domain.
    #[allow(clippy::too_many_arguments)]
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
        let envelope = input
            .current_envelope()
            .ok_or_else(|| ApiError::bad_call("the arrangement has no envelope"))?;
        if input.arrange_components().count() == 0 {
            return Err(ApiError::bad_call("the arrangement has no components"));
        }
        let solver = input.solver_type();
        let definition = input.definition();
        let mut values: Vec<(ArrangeParamRole, &cw_features::ValueInput)> = Vec::new();
        if solver != ArrangeSolverType::Box3D {
            values.push((
                ArrangeParamRole::GlobalQuantity,
                definition.global_quantity()?,
            ));
            if solver == ArrangeSolverType::TrueShape2D {
                values.push((
                    ArrangeParamRole::GrainDirection,
                    definition.grain_direction()?,
                ));
            }
        }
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
                values.extend([
                    (ArrangeParamRole::Length, length),
                    (ArrangeParamRole::Width, width),
                    (ArrangeParamRole::OriginXOffset, origin_x_offset),
                    (ArrangeParamRole::OriginYOffset, origin_y_offset),
                    (ArrangeParamRole::Quantity, quantity),
                    (ArrangeParamRole::EnvelopeSpacing, envelope_spacing),
                ]);
                EnvelopeSpec::Plane {
                    plane: plane.clone(),
                }
            }
            EnvelopeInputKind::ProfileOrFace { profiles_or_faces } => EnvelopeSpec::ProfileOrFace {
                profiles_and_faces: profiles_or_faces.clone(),
            },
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
                    (ArrangeParamRole::Length, length),
                    (ArrangeParamRole::Width, width),
                    (ArrangeParamRole::Height, height),
                    (ArrangeParamRole::OriginXOffset, origin_x_offset),
                    (ArrangeParamRole::OriginYOffset, origin_y_offset),
                    (ArrangeParamRole::CeilingClearance, ceiling_clearance),
                ]);
                EnvelopeSpec::Box3D {
                    plane: plane.clone(),
                }
            }
        };
        values.extend([
            (ArrangeParamRole::FrameWidth, envelope.frame_width()),
            (ArrangeParamRole::ObjectSpacing, envelope.object_spacing()),
            (
                ArrangeParamRole::PlacementClearance,
                envelope.placement_clearance(),
            ),
        ]);
        values.sort_by_key(|(role, _)| *role);
        let mut expressions = Vec::with_capacity(values.len());
        for (role, value) in &values {
            let expression = value_expression(*role, value);
            let v = evaluate_role(*role, &expression, context, scope)?;
            check_domain(*role, v)?;
            expressions.push((*role, expression));
        }
        let params = expressions
            .into_iter()
            .map(|(role, expression)| ArrangeParameter {
                name: names.next_name(),
                role,
                expression,
            })
            .collect();
        self.next_number += 1;
        let mut feature = ArrangeFeature {
            name: format!("Arrange{}", self.next_number),
            solver,
            advanced: input.is_advanced(),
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
        };
        feature.compute(host, context, scope, boxes, sheets);
        self.features.push(feature);
        Ok(self.features.len() - 1)
    }
}
