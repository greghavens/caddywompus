//! The move feature family (M-Z §4.2): the `MoveFeatures` collection, the
//! `MoveFeatureInput` request builder, the `MoveFeature` readback surface and
//! the `MoveFeatureDefinition` subclasses, modelled on the settled §4.2 ground
//! truth.
//!
//! Settled facts modelled here:
//! - §4.2 input-entity rules: `createInput2` holds BRepBody or BRepFace objects,
//!   **not both** (the same-kind rule runs in `createInput2` and again at
//!   `add`); `createInput` is **RETIRED** — its effect is the same as
//!   `createInput2` followed by `defineAsFreeMove(transform)`, but in a
//!   parametric design it takes **BRepBody objects only** (no faces). The
//!   non-parametric docs allow a mix of bodies, and a mix of faces and
//!   features; the static create path has no design kind, so the parametric
//!   (narrower) rule is the one modelled (capture item, `UNCERTAIN.md`).
//! - §4.2 `MoveFeatureInput` holds one "move type", set by the **last**
//!   `defineAs*` call; each method returns bool (true on success). The six
//!   methods: FreeMove (the matrix must be finite and orthogonal: no scale, no
//!   mirror — finding 11: the orthogonality check reads only the linear part,
//!   so every affine entry gets a finiteness check),
//!   TranslateXYZ (cm; `isDesignSpace` picks design space vs the owning
//!   component's space), TranslateAlongEntity (linear BRepEdge, ConstructionAxis
//!   or SketchLine; the natural direction gives the sign, the length is
//!   ignored), Rotate (the same linear entities; right-hand rule; real values
//!   in **radians**), PointToPoint (translation = target − origin; SketchPoint,
//!   ConstructionPoint and BRepVertex passed in either slot; BRepEdge and
//!   BRepFace failed in both §22.1 — the type system enforces the accepted
//!   point set) and PointToPosition (absolute target coordinates; the same
//!   point classes; `isDesignSpace` as for TranslateXYZ). All arguments are
//!   required (no defaults).
//! - §4.2 `MoveFeature`: `inputEntities` RW (needs rollTo); `transform` RW
//!   (**RETIRED**, same as FreeMove — works only when the feature is a FreeMove
//!   and fails for any other move type; setting needs rollTo); `definition`
//!   chosen by the move type; six `redefineAs*` methods (each needs rollTo,
//!   returns bool, replaces the move type; the argument rules and units are the
//!   same as the matching `defineAs*`). The definition subclasses carry the
//!   per-type RW fields (needs rollTo) and the ModelParameter getters (no
//!   rollTo); the model resolves the parameters on the feature view (the API
//!   places them on the definition objects — §4.2 "parameters appear in the
//!   model parameter table").
//! - §4.2 creation path (RESOLVED round 3): `add` fails with code 3 when
//!   `inputEntities` is empty; in a direct design the helper first sorts the
//!   input into faces and features and, if there are any, runs a
//!   face-tweak step (compute layer — not modelled here), then runs the
//!   move itself. The persisted `moveMethodType`: translate (XYZ and along
//!   entity) 0, rotate 1, point to point 2, free move 5 (also the request's
//!   initial value), point to position 6; values 3 and 4 are the align modes
//!   the API never sets. Every API-created move is stored as a plain move
//!   feature (the API layer never marks it as a move-face or move-body
//!   variant).
//! - §4.2 persistence: the move type, entity references, parameters and the
//!   `isDesignSpace` flag are all stored with the feature. §24.6 is silent on
//!   the move families, so the model allocates the parameters with provisional
//!   role strings (`XDistance`/`YDistance`/`ZDistance`, `Distance`,
//!   `Rotate Angle` — capture item, `UNCERTAIN.md`).
//! - §6.3 state pattern: the state readbacks return null for a direct feature;
//!   the role parameters resolve on both design kinds (the shared add body
//!   allocates them). `add` returns null in a non-parametric design even when
//!   it succeeds (API observable; the model returns the feature view — pin,
//!   `UNCERTAIN.md`).

use cw_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::{ConstructionPointId, SketchCurveId, SketchPointId};
use crate::parameter::ModelParameter;
use crate::sweep::ConstructionAxisId;

// ---------------------------------------------------------------------------
// The move type (§4.2, the persisted `moveMethodType`)
// ---------------------------------------------------------------------------

/// The persisted move method type (§4.2, `moveMethodType`):
/// translate 0 (XYZ and along entity — the definition variant tells them
/// apart, the persisted `moveDirectionType`), rotate 1, point to point 2,
/// free move 5 (also the request's initial value), point to position 6.
/// Values 3 and 4 are the align modes (`setAlignGeometryOriginAndTarget`,
/// `setAlignPointOriginAndTarget`), which the API never sets; they are not
/// modelled as variants.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MoveType {
    /// Translate (XYZ or along entity), persisted 0.
    Translate = 0,
    /// Rotate about an axis entity, persisted 1.
    Rotate = 1,
    /// Point to point, persisted 2.
    PointToPoint = 2,
    /// Free move (an orthogonal matrix), persisted 5 — the request's initial
    /// value.
    FreeMove = 5,
    /// Point to position, persisted 6.
    PointToPosition = 6,
}

impl MoveType {
    /// The persisted integer.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Whether a persisted value is a known move method type: 0..=6 (3 and 4
    /// are the align modes the API never sets, so they are in range but never
    /// produced by the API).
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        value >= 0 && value <= 6
    }
}

// ---------------------------------------------------------------------------
// The entity sets (§4.2)
// ---------------------------------------------------------------------------

/// One input entity of a move (§4.2 `createInput2`): a BRepBody or a BRepFace
/// in a parametric design, **not both**.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MoveEntity {
    /// A BRepBody.
    BRepBody(BodyId),
    /// A BRepFace.
    BRepFace(FaceId),
}

impl MoveEntity {
    /// The kind discriminator the same-kind rule compares: `"body"` or
    /// `"face"`.
    #[must_use]
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::BRepBody(_) => "body",
            Self::BRepFace(_) => "face",
        }
    }
}

/// The linear entity of translate-along-entity and rotate (§4.2): a linear
/// BRepEdge, a ConstructionAxis or a SketchLine. The entity's natural direction
/// gives the sign; its length is ignored (translate) / the direction follows
/// the right-hand rule (rotate). Whether a BRepEdge is linear is a kernel
/// property this layer cannot read (capture item, `UNCERTAIN.md`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MoveLinearEntity {
    /// A linear BRepEdge.
    BRepEdge(EdgeId),
    /// A ConstructionAxis.
    ConstructionAxis(ConstructionAxisId),
    /// A SketchLine.
    SketchLine(SketchCurveId),
}

/// The point entity of point-to-point and point-to-position (§4.2 + §22.1):
/// a SketchPoint, a ConstructionPoint or a BRepVertex. The headers do not list
/// the accepted point classes for point-to-point (they do for
/// point-to-position); §22.1 only settles that BRepEdge and BRepFace failed in
/// both slots — the type system enforces the accepted set (the full accepted
/// set is a capture item, `UNCERTAIN.md`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MovePointEntity {
    /// A SketchPoint.
    SketchPoint(SketchPointId),
    /// A ConstructionPoint.
    ConstructionPoint(ConstructionPointId),
    /// A BRepVertex.
    BRepVertex(VertexId),
}

// ---------------------------------------------------------------------------
// The FreeMove transform (§4.2)
// ---------------------------------------------------------------------------

/// The FreeMove transform (§4.2): the API takes a Matrix3D that must be
/// **orthogonal — no scale, no mirror**. The matrix layout is a capture item
/// (`UNCERTAIN.md`); the model stores the row-major entries of a 3×4 affine
/// matrix (three rows of `[r00 r01 r02 tx]`, ...).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoveTransform {
    /// The row-major 3×4 affine rows (layout capture item).
    rows: [[f64; 4]; 3],
}

impl MoveTransform {
    /// The identity matrix (the request's implicit FreeMove default).
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            rows: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        }
    }

    /// A pure translation (cm).
    #[must_use]
    pub const fn translation(x: f64, y: f64, z: f64) -> Self {
        Self {
            rows: [[1.0, 0.0, 0.0, x], [0.0, 1.0, 0.0, y], [0.0, 0.0, 1.0, z]],
        }
    }

    /// Builds the transform from three row-major `[r00 r01 r02 tx]` rows.
    #[must_use]
    pub const fn from_rows(rows: [[f64; 4]; 3]) -> Self {
        Self { rows }
    }

    /// The row-major 3×4 affine rows.
    #[must_use]
    pub const fn rows(&self) -> &[[f64; 4]; 3] {
        &self.rows
    }

    /// Whether every entry of the 3×4 affine rows is finite (finding 11): a NaN
    /// or infinite **translation** column passes [`is_orthogonal`], which reads
    /// only the linear part — so the finiteness of all twelve entries is a
    /// separate rule.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.rows.iter().flatten().all(|v| v.is_finite())
    }

    /// Whether the 3×3 linear part is orthogonal with unit columns and a
    /// positive determinant (§4.2: no scale, no mirror). The tolerance is
    /// 1e-9 — the API's tolerance is a capture item (`UNCERTAIN.md`).
    pub fn is_orthogonal(&self) -> bool {
        const TOL: f64 = 1e-9;
        let r = &self.rows;
        // The columns of the linear part.
        let c0 = [r[0][0], r[1][0], r[2][0]];
        let c1 = [r[0][1], r[1][1], r[2][1]];
        let c2 = [r[0][2], r[1][2], r[2][2]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        // Unit columns (no scale).
        if (dot(c0, c0) - 1.0).abs() > TOL
            || (dot(c1, c1) - 1.0).abs() > TOL
            || (dot(c2, c2) - 1.0).abs() > TOL
        {
            return false;
        }
        // Pairwise orthogonality.
        if dot(c0, c1).abs() > TOL || dot(c0, c2).abs() > TOL || dot(c1, c2).abs() > TOL {
            return false;
        }
        // Positive determinant (no mirror).
        let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        (det - 1.0).abs() <= TOL
    }
}

/// The full FreeMove transform rule (§4.2) as one gate (finding 11): every
/// affine entry finite — a NaN or infinite translation passes
/// [`MoveTransform::is_orthogonal`], which reads only the linear part — and
/// the 3×3 linear part orthogonal (no scale, no mirror). Both violations fail
/// with [`FeatureError::InvalidArgument`] (code 3).
fn check_transform(transform: &MoveTransform) -> Result<(), FeatureError> {
    if !transform.is_finite() {
        return Err(FeatureError::InvalidArgument(
            "the matrix entries must be finite (§4.2)",
        ));
    }
    if !transform.is_orthogonal() {
        return Err(FeatureError::InvalidArgument(
            "the matrix must be orthogonal: no scale, no mirror (§4.2)",
        ));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The definition (§4.2)
// ---------------------------------------------------------------------------

/// The move definition (§4.2): `MoveFeatureDefinition` is the abstract base
/// (its only member is the `parentMoveFeature` getter — the model resolves it
/// through the owning feature view); the enum variants are the six subclasses,
/// chosen by the move type. The per-type RW fields need rollTo; the
/// ModelParameter getters (resolved on the feature view — §4.2) need none.
#[derive(Clone, Debug, PartialEq)]
pub enum MoveFeatureDefinition {
    /// `MoveFeatureFreeMoveDefinition`: `transform` Matrix3D RW (orthogonal).
    FreeMove {
        /// The orthogonal matrix (no scale, no mirror).
        transform: MoveTransform,
    },
    /// `MoveFeatureTranslateXYZDefinition`: `xDistance`/`yDistance`/`zDistance`
    /// ModelParameters; `isDesignSpace` RW.
    TranslateXYZ {
        /// The x offset (`xDistance`).
        x: ValueInput,
        /// The y offset (`yDistance`).
        y: ValueInput,
        /// The z offset (`zDistance`).
        z: ValueInput,
        /// The coordinate-space flag (`isDesignSpace`).
        is_design_space: bool,
    },
    /// `MoveFeatureTranslateAlongEntityDefinition`: `linearEntity` RW;
    /// `distance` ModelParameter.
    TranslateAlongEntity {
        /// The linear direction entity (`linearEntity`).
        linear_entity: MoveLinearEntity,
        /// The distance (`distance`).
        distance: ValueInput,
    },
    /// `MoveFeatureRotateDefinition`: `axisEntity` RW; `angle` ModelParameter
    /// (the header's description wrongly calls it a distance; it is the
    /// rotation angle).
    Rotate {
        /// The rotation axis entity (`axisEntity`).
        axis_entity: MoveLinearEntity,
        /// The rotation angle in radians (`angle`).
        angle: ValueInput,
    },
    /// `MoveFeaturePointToPointDefinition`: `originPoint`/`targetPoint` RW.
    PointToPoint {
        /// The origin point (`originPoint`).
        origin_point: MovePointEntity,
        /// The target point (`targetPoint`).
        target_point: MovePointEntity,
    },
    /// `MoveFeaturePointToPositionDefinition`: `point` RW;
    /// `xDistance`/`yDistance`/`zDistance` ModelParameters; `isDesignSpace` RW.
    PointToPosition {
        /// The point (`point`).
        point: MovePointEntity,
        /// The absolute x target coordinate (`xDistance`).
        x: ValueInput,
        /// The absolute y target coordinate (`yDistance`).
        y: ValueInput,
        /// The absolute z target coordinate (`zDistance`).
        z: ValueInput,
        /// The coordinate-space flag (`isDesignSpace`).
        is_design_space: bool,
    },
}

impl MoveFeatureDefinition {
    /// The persisted move type (§4.2, `moveMethodType`): both
    /// translate variants persist 0 (the persisted `moveDirectionType` tells
    /// them apart; the model keeps the distinction in the variant).
    #[must_use]
    pub const fn move_type(&self) -> MoveType {
        match self {
            Self::FreeMove { .. } => MoveType::FreeMove,
            Self::TranslateXYZ { .. } | Self::TranslateAlongEntity { .. } => MoveType::Translate,
            Self::Rotate { .. } => MoveType::Rotate,
            Self::PointToPoint { .. } => MoveType::PointToPoint,
            Self::PointToPosition { .. } => MoveType::PointToPosition,
        }
    }
}

// ---------------------------------------------------------------------------
// The input (§4.2)
// ---------------------------------------------------------------------------

/// The `MoveFeatureInput` request builder (§4.2): the input entities, the one
/// move type (set by the last `defineAs*` call) and `targetBaseFeature`.
#[derive(Clone, Debug, Default)]
pub struct MoveFeatureInput {
    /// `inputEntities` (§4.2): BRepBody or BRepFace in a parametric design,
    /// not both. The input-side setter stores without validating (the checks
    /// run at `createInput2` and at `add`, the mirror precedent).
    input_entities: Vec<MoveEntity>,
    /// The one move type, set by the last `defineAs*` call (§4.2); null until
    /// one runs. The RETIRED `transform` property feeds the FreeMove
    /// definition.
    definition: Option<MoveFeatureDefinition>,
    /// `targetBaseFeature` (§4.2): null by default.
    target_base_feature: Option<FeatureId>,
}

impl MoveFeatureInput {
    /// The input constructor (§4.2): no defaults for the move type — it is set
    /// by the last `defineAs*` call (all arguments are required, no defaults).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `inputEntities` (§4.2).
    #[must_use]
    pub fn input_entities(&self) -> &[MoveEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set, §4.2): stores without validating (the checks run
    /// at `createInput2` and at `add`).
    pub fn set_input_entities(&mut self, input_entities: Vec<MoveEntity>) {
        self.input_entities = input_entities;
    }

    /// The current definition (the last `defineAs*` call), when one has run.
    #[must_use]
    pub const fn definition(&self) -> Option<&MoveFeatureDefinition> {
        self.definition.as_ref()
    }

    /// `transform` (get, §4.2, **RETIRED**, same as FreeMove): the FreeMove
    /// transform when the definition is a FreeMove, otherwise null.
    #[must_use]
    pub fn transform(&self) -> Option<MoveTransform> {
        match &self.definition {
            Some(MoveFeatureDefinition::FreeMove { transform }) => Some(*transform),
            _ => None,
        }
    }

    /// `transform` (set, §4.2, **RETIRED**, same as FreeMove): the transform
    /// rule applies (a non-finite or non-orthogonal matrix is rejected with
    /// code 3 and the definition is left unchanged).
    ///
    /// # Errors
    /// [`FeatureError::InvalidArgument`] for a non-finite or non-orthogonal
    /// matrix.
    pub fn set_transform(&mut self, transform: MoveTransform) -> Result<(), FeatureError> {
        check_transform(&transform)?;
        self.definition = Some(MoveFeatureDefinition::FreeMove { transform });
        Ok(())
    }

    /// `targetBaseFeature` (§4.2).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §4.2).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }

    /// `defineAsFreeMove(transform)` (§4.2): the matrix must be finite and
    /// orthogonal — no scale, no mirror. Returns true on success; a
    /// non-finite or non-orthogonal matrix returns false and leaves the
    /// definition unchanged.
    pub fn define_as_free_move(&mut self, transform: MoveTransform) -> bool {
        if check_transform(&transform).is_err() {
            return false;
        }
        self.definition = Some(MoveFeatureDefinition::FreeMove { transform });
        true
    }

    /// `defineAsTranslateXYZ(x, y, z, isDesignSpace)` (§4.2): real values in
    /// cm; `isDesignSpace=true` measures in the root component's space, false
    /// in the owning component's space. Returns true on success.
    pub fn define_as_translate_xyz(
        &mut self,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> bool {
        self.definition = Some(MoveFeatureDefinition::TranslateXYZ {
            x,
            y,
            z,
            is_design_space,
        });
        true
    }

    /// `defineAsTranslateAlongEntity(linearEntity, distance)` (§4.2): the
    /// entity's natural direction gives the sign; its length is ignored.
    /// Returns true on success (the entity set is enforced by
    /// [`MoveLinearEntity`]).
    pub fn define_as_translate_along_entity(
        &mut self,
        linear_entity: MoveLinearEntity,
        distance: ValueInput,
    ) -> bool {
        self.definition = Some(MoveFeatureDefinition::TranslateAlongEntity {
            linear_entity,
            distance,
        });
        true
    }

    /// `defineAsRotate(axisEntity, angle)` (§4.2): direction follows the
    /// right-hand rule about the entity's natural direction; real values in
    /// radians. Returns true on success.
    pub fn define_as_rotate(&mut self, axis_entity: MoveLinearEntity, angle: ValueInput) -> bool {
        self.definition = Some(MoveFeatureDefinition::Rotate { axis_entity, angle });
        true
    }

    /// `defineAsPointToPoint(originPoint, targetPoint)` (§4.2): the
    /// translation equals target minus origin. The headers do not list the
    /// accepted point classes; §22.1 settles that BRepEdge and BRepFace failed
    /// in both slots — the type system enforces the accepted set
    /// ([`MovePointEntity`]). Returns true on success.
    pub fn define_as_point_to_point(
        &mut self,
        origin_point: MovePointEntity,
        target_point: MovePointEntity,
    ) -> bool {
        self.definition = Some(MoveFeatureDefinition::PointToPoint {
            origin_point,
            target_point,
        });
        true
    }

    /// `defineAsPointToPosition(point, x, y, z, isDesignSpace)` (§4.2): the
    /// point is a SketchPoint, ConstructionPoint or BRepVertex; x, y, z are
    /// the absolute target coordinates (the point's current coordinates mean
    /// "no move"); `isDesignSpace` as for TranslateXYZ. Returns true on
    /// success.
    pub fn define_as_point_to_position(
        &mut self,
        point: MovePointEntity,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> bool {
        self.definition = Some(MoveFeatureDefinition::PointToPosition {
            point,
            x,
            y,
            z,
            is_design_space,
        });
        true
    }
}

// ---------------------------------------------------------------------------
// The state (§6.3)
// ---------------------------------------------------------------------------

/// The stored move state (§4.2 + §6.3): the input entities, the definition and
/// the role parameters allocated at `add`. Stored on parametric designs only;
/// a direct feature has no state (its state readbacks return null).
#[derive(Clone, Debug)]
pub struct MoveState {
    input_entities: Vec<MoveEntity>,
    definition: MoveFeatureDefinition,
    /// The role parameter(s) allocated at `add`, in allocation order.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl MoveState {
    fn new(input: &MoveFeatureInput) -> Self {
        // `create_move` rejects an unset definition before the state is
        // stored, so the fallback is unreachable.
        let definition = input
            .definition
            .clone()
            .unwrap_or(MoveFeatureDefinition::FreeMove {
                transform: MoveTransform::identity(),
            });
        Self {
            input_entities: input.input_entities.clone(),
            definition,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The input entities (§4.2).
    #[must_use]
    pub fn input_entities(&self) -> &[MoveEntity] {
        &self.input_entities
    }

    /// The definition (§4.2).
    #[must_use]
    pub const fn definition(&self) -> &MoveFeatureDefinition {
        &self.definition
    }

    /// The role parameters, in allocation order.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }

    fn set_input_entities(&mut self, input_entities: Vec<MoveEntity>) {
        self.input_entities = input_entities;
    }

    fn set_definition(&mut self, definition: MoveFeatureDefinition) {
        self.definition = definition;
    }
}

// ---------------------------------------------------------------------------
// The validation and the role allocation (§4.2)
// ---------------------------------------------------------------------------

/// The `createInput2` same-kind rule (§4.2): the collection holds BRepBody or
/// BRepFace objects, **not both**. An empty collection passes here (the §4.2
/// empty-entity failure is settled for `add`, not for the input path).
fn validate_move_entity_kinds(entities: &[MoveEntity]) -> Result<(), FeatureError> {
    let Some(&first_entity) = entities.first() else {
        return Ok(());
    };
    let first = first_entity.kind();
    if entities.iter().all(|e| e.kind() == first) {
        return Ok(());
    }
    Err(FeatureError::InvalidArgument(
        "the input entities must be BRepBody or BRepFace, not both (§4.2)",
    ))
}

/// The role parameters a move allocates at `add` (§4.2: parameters appear in
/// the model parameter table). §24.6 is silent on the move families, so the
/// role strings are provisional (capture item, `UNCERTAIN.md`); the API member
/// names supply them — `XDistance`/`YDistance`/`ZDistance` for the two
/// XYZ-style types, `Distance` for translate-along-entity and the existing
/// §24.6 role `Rotate Angle` for rotate (the header wrongly calls it a
/// distance). FreeMove and PointToPoint carry no parameter.
const MOVE_ROLES_XYZ: &[&str] = &["XDistance", "YDistance", "ZDistance"];
const MOVE_ROLES_DISTANCE: &[&str] = &["Distance"];
const MOVE_ROLES_ANGLE: &[&str] = &["Rotate Angle"];
const MOVE_ROLES_NONE: &[&str] = &[];

/// The roles for a move definition (§4.2), in allocation order.
fn move_roles(definition: &MoveFeatureDefinition) -> &'static [&'static str] {
    match definition {
        MoveFeatureDefinition::TranslateXYZ { .. }
        | MoveFeatureDefinition::PointToPosition { .. } => MOVE_ROLES_XYZ,
        MoveFeatureDefinition::TranslateAlongEntity { .. } => MOVE_ROLES_DISTANCE,
        MoveFeatureDefinition::Rotate { .. } => MOVE_ROLES_ANGLE,
        MoveFeatureDefinition::FreeMove { .. } | MoveFeatureDefinition::PointToPoint { .. } => {
            MOVE_ROLES_NONE
        }
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§4.2)
// ---------------------------------------------------------------------------

/// §4.2 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for an empty entity collection, a same-kind violation or an unset
/// move type (no `defineAs*` call — the request's initial value is FreeMove,
/// capture item, `UNCERTAIN.md`).
pub fn add_move(comp: &mut Component, input: &MoveFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_move(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§4.2): the entity list and
/// the move type are validated, the feature is created with the role
/// parameters of its move type, and the state is stored on parametric designs
/// only. In a direct design the real helper first sorts the input into faces
/// and features and runs a face-tweak step before the move (compute
/// layer — not modelled at this layer, `UNCERTAIN.md`).
/// The bodies among move entities (§3.5: the removed-body check reads them).
fn entity_bodies(entities: &[MoveEntity]) -> Vec<BodyId> {
    entities
        .iter()
        .filter_map(|entity| match entity {
            MoveEntity::BRepBody(body) => Some(*body),
            MoveEntity::BRepFace(_) => None,
        })
        .collect()
}

fn create_move(comp: &mut Component, input: &MoveFeatureInput) -> Result<FeatureId, FeatureError> {
    // §4.2: `add` fails with code 3 when `inputEntities` is empty.
    if input.input_entities.is_empty() {
        return Err(FeatureError::InvalidArgument(
            "inputEntities is empty (§4.2)",
        ));
    }
    // The `createInput2` same-kind rule (BRepBody or BRepFace, not both).
    validate_move_entity_kinds(&input.input_entities)?;
    // §3.5: a body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&entity_bodies(&input.input_entities))?;
    // The move type comes from the last `defineAs*` call; with none the model
    // fails (the request's initial value is FreeMove — capture item,
    // `UNCERTAIN.md`).
    let Some(definition) = input.definition.as_ref() else {
        return Err(FeatureError::InvalidArgument(
            "the move type is unset: no defineAs* call (§4.2)",
        ));
    };
    let roles = move_roles(definition);

    // The request executes: the role parameters are allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Move, roles)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Move, roles)
    };

    // The state is stored on parametric designs only (the §6.3 state pattern):
    // a direct feature has no timeline object, so its state readbacks return
    // null. The role parameters exist on both design kinds (the shared add
    // body allocates them).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh move feature is not live",
                ));
            }
        };
        let mut state = MoveState::new(input);
        state.set_param_ids(param_ids);
        comp.set_move_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The collection view (§4.2)
// ---------------------------------------------------------------------------

/// The `MoveFeatures` collection (§4.2): `item`, `count`, `itemByName`,
/// `createInput` (RETIRED), `createInput2` and `add` (listed in the order item,
/// count, createInput, add, itemByName, createInput2).
#[derive(Clone, Copy, Debug)]
pub struct MoveFeatures<'a> {
    comp: &'a Component,
}

impl<'a> MoveFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Move features in creation order (§4.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Move)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§4.2): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<MoveFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(MoveFeature::new(self.comp, id))
    }

    /// `count` (§4.2): the live Move features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName` (§4.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<MoveFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(MoveFeature::new(self.comp, id))
    }

    /// §4.2 `createInput(inputEntities, transform)` — **RETIRED**: its effect
    /// is the same as `createInput2` followed by `defineAsFreeMove(transform)`,
    /// but in a parametric design it takes **BRepBody objects only** (no
    /// faces).
    #[must_use]
    pub fn create_input(
        input_entities: Vec<MoveEntity>,
        transform: MoveTransform,
    ) -> MoveFeatureInput {
        let mut input = MoveFeatureInput::new();
        input.input_entities = input_entities;
        input.definition = Some(MoveFeatureDefinition::FreeMove { transform });
        input
    }

    /// §4.2 `createInput` from the raw API: a null entity list fails with code
    /// 3 first, then a null transform (the argument order is a capture item,
    /// `UNCERTAIN.md`), then the parametric bodies-only rule.
    ///
    /// # Errors
    /// [`FeatureError::NullArgument`] for a null entity list or transform;
    /// [`FeatureError::InvalidArgument`] for a face entity (the parametric
    /// rule takes BRepBody objects only).
    pub fn create_input_raw(
        input_entities: Option<Vec<MoveEntity>>,
        transform: Option<MoveTransform>,
    ) -> Result<MoveFeatureInput, FeatureError> {
        // The null checks run in argument order: entities, then transform.
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let Some(transform) = transform else {
            return Err(FeatureError::NullArgument("transform"));
        };
        // The parametric entity set: BRepBody objects only (no faces).
        if input_entities
            .iter()
            .any(|e| !matches!(e, MoveEntity::BRepBody(_)))
        {
            return Err(FeatureError::InvalidArgument(
                "createInput takes BRepBody objects only (§4.2)",
            ));
        }
        Ok(MoveFeatures::create_input(input_entities, transform))
    }

    /// §4.2 `createInput2(inputEntities)`: in a parametric design the
    /// collection holds BRepBody or BRepFace objects, **not both** (the
    /// same-kind rule runs here and again at `add`).
    #[must_use]
    pub fn create_input2(input_entities: Vec<MoveEntity>) -> MoveFeatureInput {
        let mut input = MoveFeatureInput::new();
        input.input_entities = input_entities;
        input
    }

    /// §4.2 `createInput2` from the raw API: a null entity list fails with
    /// code 3 first, then the same-kind validation.
    ///
    /// # Errors
    /// [`FeatureError::NullArgument`] for a null entity list;
    /// [`FeatureError::InvalidArgument`] for a mixed-kind list.
    pub fn create_input2_raw(
        input_entities: Option<Vec<MoveEntity>>,
    ) -> Result<MoveFeatureInput, FeatureError> {
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        validate_move_entity_kinds(&input_entities)?;
        Ok(MoveFeatures::create_input2(input_entities))
    }

    /// §4.2 `add(input)`: creates the move. See [`add_move`].
    pub fn add(
        comp: &mut Component,
        input: &mut MoveFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_move(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The feature view (§4.2)
// ---------------------------------------------------------------------------

/// The `MoveFeature` readback surface (§4.2).
#[derive(Clone, Copy, Debug)]
pub struct MoveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> MoveFeature<'a> {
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

    fn state(&self) -> Option<&'a MoveState> {
        self.comp.move_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// move parameters resolve on **both design kinds** (§4.2: parameters
    /// appear in the model parameter table; the shared add body allocates
    /// them) — the mirror precedent.
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `inputEntities` (get, §4.2): null for a direct feature (§6.3).
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [MoveEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `transform` (get, §4.2, **RETIRED**, same as FreeMove): the FreeMove
    /// transform; null for any other move type (the property works only for
    /// FreeMove) and for a direct feature (§6.3).
    #[must_use]
    pub fn transform(&self) -> Option<MoveTransform> {
        let s = self.state()?;
        match s.definition() {
            MoveFeatureDefinition::FreeMove { transform } => Some(*transform),
            _ => None,
        }
    }

    /// `definition` (§4.2): the definition object chosen by the move type —
    /// modelled as the enum itself. Null for a direct feature (§6.3 state
    /// pattern). The API places the ModelParameter getters
    /// (`xDistance`/`yDistance`/`zDistance`/`distance`/`angle`) on the
    /// definition subclasses; the model resolves them on the feature view
    /// (they need no rollTo and exist on both design kinds).
    #[must_use]
    pub fn definition(&self) -> Option<MoveFeatureDefinition> {
        self.state().map(|s| s.definition().clone())
    }

    /// The definition's `xDistance` parameter (§4.2,
    /// `MoveFeatureTranslateXYZDefinition` / `MoveFeaturePointToPositionDefinition`):
    /// `None` when the move type carries no such parameter.
    #[must_use]
    pub fn x_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("XDistance")
    }

    /// The definition's `yDistance` parameter (§4.2).
    #[must_use]
    pub fn y_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("YDistance")
    }

    /// The definition's `zDistance` parameter (§4.2).
    #[must_use]
    pub fn z_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("ZDistance")
    }

    /// The definition's `distance` parameter (§4.2,
    /// `MoveFeatureTranslateAlongEntityDefinition`).
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Distance")
    }

    /// The definition's `angle` parameter (§4.2, `MoveFeatureRotateDefinition`;
    /// the header's description wrongly calls it a distance — it is the
    /// rotation angle).
    #[must_use]
    pub fn angle(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Rotate Angle")
    }

    // -----------------------------------------------------------------------
    // The gated setters (§4.2): associated functions over the component, the
    // house pattern for feature-side setters (chamfer §8.4 precedent).
    // -----------------------------------------------------------------------

    /// `inputEntities` (set [RB], §4.2): the roll-back gate first (code 3 when
    /// not editable), then the same-kind validation as `createInput2`.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<MoveEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        validate_move_entity_kinds(&entities)?;
        comp.check_body_inputs(&entity_bodies(&entities))?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_input_entities(entities);
        }
        Ok(())
    }

    /// `transform` (set [RB], §4.2, **RETIRED**, same as FreeMove): the
    /// roll-back gate first, then the FreeMove-only rule (code 3 for any other
    /// move type), then the transform rule (finite entries, orthogonal linear
    /// part). Stores the FreeMove definition.
    ///
    /// # Errors
    /// Code 3 from the roll-back gate when not editable;
    /// [`FeatureError::InvalidArgument`] for a non-FreeMove feature or a
    /// non-finite or non-orthogonal matrix.
    pub fn set_transform(
        comp: &mut Component,
        feature: FeatureId,
        transform: MoveTransform,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        // The FreeMove-only rule (§4.2): fails for any other move type.
        let is_free_move = comp
            .move_state(feature)
            .is_some_and(|s| s.definition().move_type() == MoveType::FreeMove);
        if !is_free_move {
            return Err(FeatureError::InvalidArgument(
                "transform works only when the feature is a FreeMove (§4.2)",
            ));
        }
        check_transform(&transform)?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::FreeMove { transform });
        }
        Ok(())
    }

    /// `redefineAsFreeMove(transform)` (§4.2): the roll-back gate first, then
    /// the transform rule (finite entries, orthogonal linear part); replaces
    /// the move type. Returns `Ok(true)` on success (the API bool return; a
    /// failure is the Err). The role parameters are **not** re-allocated
    /// (capture item, `UNCERTAIN.md`).
    ///
    /// # Errors
    /// Code 3 from the roll-back gate when not editable;
    /// [`FeatureError::InvalidArgument`] for a non-finite or non-orthogonal
    /// matrix.
    pub fn redefine_as_free_move(
        comp: &mut Component,
        feature: FeatureId,
        transform: MoveTransform,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        check_transform(&transform)?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::FreeMove { transform });
        }
        Ok(true)
    }

    /// `redefineAsTranslateXYZ(x, y, z, isDesignSpace)` (§4.2): the roll-back
    /// gate first; replaces the move type. Returns `Ok(true)` on success.
    pub fn redefine_as_translate_xyz(
        comp: &mut Component,
        feature: FeatureId,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::TranslateXYZ {
                x,
                y,
                z,
                is_design_space,
            });
        }
        Ok(true)
    }

    /// `redefineAsTranslateAlongEntity(linearEntity, distance)` (§4.2): the
    /// roll-back gate first; replaces the move type. Returns `Ok(true)` on
    /// success.
    pub fn redefine_as_translate_along_entity(
        comp: &mut Component,
        feature: FeatureId,
        linear_entity: MoveLinearEntity,
        distance: ValueInput,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::TranslateAlongEntity {
                linear_entity,
                distance,
            });
        }
        Ok(true)
    }

    /// `redefineAsRotate(axisEntity, angle)` (§4.2): the roll-back gate first;
    /// replaces the move type. Returns `Ok(true)` on success.
    pub fn redefine_as_rotate(
        comp: &mut Component,
        feature: FeatureId,
        axis_entity: MoveLinearEntity,
        angle: ValueInput,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::Rotate { axis_entity, angle });
        }
        Ok(true)
    }

    /// `redefineAsPointToPoint(originPoint, targetPoint)` (§4.2): the roll-back
    /// gate first; replaces the move type. Returns `Ok(true)` on success.
    pub fn redefine_as_point_to_point(
        comp: &mut Component,
        feature: FeatureId,
        origin_point: MovePointEntity,
        target_point: MovePointEntity,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::PointToPoint {
                origin_point,
                target_point,
            });
        }
        Ok(true)
    }

    /// `redefineAsPointToPosition(point, x, y, z, isDesignSpace)` (§4.2): the
    /// roll-back gate first; replaces the move type. Returns `Ok(true)` on
    /// success.
    pub fn redefine_as_point_to_position(
        comp: &mut Component,
        feature: FeatureId,
        point: MovePointEntity,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.set_definition(MoveFeatureDefinition::PointToPosition {
                point,
                x,
                y,
                z,
                is_design_space,
            });
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::{Component, add_move};

    fn entities() -> Vec<MoveEntity> {
        vec![
            MoveEntity::BRepBody(BodyId::new(0)),
            MoveEntity::BRepBody(BodyId::new(1)),
        ]
    }

    fn face_entities() -> Vec<MoveEntity> {
        vec![
            MoveEntity::BRepFace(FaceId::new(0)),
            MoveEntity::BRepFace(FaceId::new(1)),
        ]
    }

    #[test]
    fn move_type_api_values_and_range() {
        assert_eq!(MoveType::Translate.api_value(), 0);
        assert_eq!(MoveType::Rotate.api_value(), 1);
        assert_eq!(MoveType::PointToPoint.api_value(), 2);
        assert_eq!(MoveType::FreeMove.api_value(), 5);
        assert_eq!(MoveType::PointToPosition.api_value(), 6);
        // 3 and 4 are the align modes the API never sets — in range, never
        // produced.
        assert!(MoveType::in_range(3));
        assert!(MoveType::in_range(4));
        assert!(!MoveType::in_range(-1));
        assert!(!MoveType::in_range(7));
    }

    #[test]
    fn transform_orthogonality() {
        assert!(MoveTransform::identity().is_orthogonal());
        assert!(MoveTransform::translation(1.0, 2.0, 3.0).is_orthogonal());
        // A scaled column: scale, not orthogonal.
        let scaled = MoveTransform::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]);
        assert!(!scaled.is_orthogonal());
        // A mirrored column: det −1, not orthogonal.
        let mirrored = MoveTransform::from_rows([
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]);
        assert!(!mirrored.is_orthogonal());
        // A 90° rotation about Z: orthogonal.
        let rotated = MoveTransform::from_rows([
            [0.0, -1.0, 0.0, 5.0],
            [1.0, 0.0, 0.0, 6.0],
            [0.0, 0.0, 1.0, 7.0],
        ]);
        assert!(rotated.is_orthogonal());
    }

    #[test]
    fn input_defaults() {
        let input = MoveFeatureInput::new();
        assert!(input.input_entities().is_empty());
        assert!(input.definition().is_none());
        assert!(input.transform().is_none());
        assert!(input.target_base_feature().is_none());
    }

    #[test]
    fn define_as_last_call_wins() {
        let mut input = MoveFeatureInput::new();
        assert!(input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(2.0),
            ValueInput::Real(3.0),
            false,
        ));
        assert_eq!(
            input.definition().map(MoveFeatureDefinition::move_type),
            Some(MoveType::Translate)
        );
        assert!(input.define_as_rotate(
            MoveLinearEntity::BRepEdge(EdgeId::new(0)),
            ValueInput::Real(0.5),
        ));
        assert_eq!(
            input.definition().map(MoveFeatureDefinition::move_type),
            Some(MoveType::Rotate)
        );
        assert!(input.define_as_point_to_point(
            MovePointEntity::BRepVertex(VertexId::new(0)),
            MovePointEntity::BRepVertex(VertexId::new(1)),
        ));
        assert_eq!(
            input.definition().map(MoveFeatureDefinition::move_type),
            Some(MoveType::PointToPoint)
        );
        // The FreeMove type also replaces (and the transform property feeds it).
        assert!(input.define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0)));
        assert_eq!(
            input.definition().map(MoveFeatureDefinition::move_type),
            Some(MoveType::FreeMove)
        );
        assert_eq!(
            input.transform(),
            Some(MoveTransform::translation(1.0, 0.0, 0.0))
        );
    }

    #[test]
    fn define_as_free_move_rejects_non_orthogonal() {
        let mut input = MoveFeatureInput::new();
        let scaled = MoveTransform::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]);
        assert!(!input.define_as_free_move(scaled));
        assert!(input.definition().is_none());
        // The transform property setter rejects the same matrix (code 3).
        assert!(input.set_transform(scaled).is_err());
        assert!(input.set_transform(MoveTransform::identity()).is_ok());
        assert_eq!(input.transform(), Some(MoveTransform::identity()));
    }

    #[test]
    fn nonfinite_transform_entries_are_rejected_everywhere() {
        // Finding 11: an identity linear matrix with a NaN translation passes
        // the orthogonality check (which reads only the linear part), so the
        // finiteness of every affine entry is a separate rule — on both the
        // creation side (the input setters) and the redefinition side (the
        // feature setters).
        let nan_translation = MoveTransform::from_rows([
            [1.0, 0.0, 0.0, f64::NAN],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]);
        let inf_translation = MoveTransform::from_rows([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, f64::INFINITY],
        ]);
        // The hole the finding describes: orthogonality alone accepts both.
        assert!(nan_translation.is_orthogonal());
        assert!(inf_translation.is_orthogonal());
        assert!(!nan_translation.is_finite());
        assert!(!inf_translation.is_finite());

        // Creation side: the retired transform setter and defineAsFreeMove
        // reject the non-finite matrices; a valid one still settles.
        let mut input = MoveFeatureInput::new();
        let err = input.set_transform(nan_translation).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert!(input.transform().is_none());
        assert!(!input.define_as_free_move(inf_translation));
        assert!(input.definition().is_none());
        assert!(input.set_transform(MoveTransform::identity()).is_ok());

        // Redefinition side: the roll-back gate first, then the transform rule.
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_free_move(MoveTransform::identity());
        let id = add_move(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        // A valid transform settles first (the readback baseline).
        MoveFeature::set_transform(&mut comp, id, MoveTransform::translation(1.0, 0.0, 0.0))
            .unwrap();
        let err = MoveFeature::set_transform(&mut comp, id, nan_translation).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        let err = MoveFeature::redefine_as_free_move(&mut comp, id, inf_translation).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // The stored definition is unchanged by both failures.
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            view.transform(),
            Some(MoveTransform::translation(1.0, 0.0, 0.0))
        );
    }

    #[test]
    fn create_input2_same_kind_rule() {
        // Bodies: ok. Faces: ok. Mixed: code 3.
        let input = MoveFeatures::create_input2(entities());
        assert_eq!(input.input_entities().len(), 2);
        let input = MoveFeatures::create_input2(face_entities());
        assert_eq!(input.input_entities().len(), 2);
        let mut mixed = entities();
        mixed.push(MoveEntity::BRepFace(FaceId::new(0)));
        let err = MoveFeatures::create_input2_raw(Some(mixed)).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // Null entities: code 3 first.
        let err = MoveFeatures::create_input2_raw(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
    }

    #[test]
    fn create_input_retired_bodies_only() {
        // The parametric rule: BRepBody objects only.
        let input = MoveFeatures::create_input(entities(), MoveTransform::identity());
        assert_eq!(
            input.definition().map(MoveFeatureDefinition::move_type),
            Some(MoveType::FreeMove)
        );
        // A face fails the bodies-only rule.
        let err =
            MoveFeatures::create_input_raw(Some(face_entities()), Some(MoveTransform::identity()))
                .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        // Null order: entities first, then transform.
        let err =
            MoveFeatures::create_input_raw(None, Some(MoveTransform::identity())).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
        let err = MoveFeatures::create_input_raw(Some(entities()), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("transform")));
    }

    #[test]
    fn add_creates_feature_with_xyz_roles() {
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(2.0),
            ValueInput::Real(3.0),
            true,
        );
        let id = MoveFeatures::add(&mut comp, &mut input).unwrap();
        assert_eq!(comp.feature(id).unwrap().class(), FeatureClass::Move);
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        // The three XYZ roles resolve (§24.6 silent — provisional).
        assert!(view.x_distance().is_some());
        assert!(view.y_distance().is_some());
        assert!(view.z_distance().is_some());
        assert!(view.distance().is_none());
        assert!(view.angle().is_none());
        // The state readbacks.
        assert_eq!(view.input_entities(), Some(&entities()[..]));
        assert!(view.transform().is_none());
        let definition = view.definition().unwrap();
        assert_eq!(definition.move_type(), MoveType::Translate);
    }

    #[test]
    fn add_empty_entities_fails_code_3() {
        let mut comp = Component::new();
        let mut input = MoveFeatureInput::new();
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            false,
        );
        let err = add_move(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
    }

    #[test]
    fn add_without_define_as_fails_code_3() {
        let mut comp = Component::new();
        let input = MoveFeatures::create_input2(entities());
        let err = add_move(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        assert_eq!(MoveFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_roles_per_move_type() {
        // Rotate: one role ("Rotate Angle").
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_rotate(
            MoveLinearEntity::BRepEdge(EdgeId::new(0)),
            ValueInput::Real(0.5),
        );
        let id = add_move(&mut comp, &input).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.angle().is_some());
        assert!(view.x_distance().is_none());
        assert_eq!(view.angle().unwrap().role(), "Rotate Angle");
        assert_eq!(view.angle().unwrap().units(), "rad");
        assert!(comp.feature(id).is_some());

        // PointToPoint: no roles.
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_point_to_point(
            MovePointEntity::BRepVertex(VertexId::new(0)),
            MovePointEntity::BRepVertex(VertexId::new(1)),
        );
        add_move(&mut comp, &input).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.feature().unwrap().parameters().is_empty());
        assert!(view.angle().is_none());

        // FreeMove: no roles.
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0));
        add_move(&mut comp, &input).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.transform().is_some());
        assert!(view.definition().unwrap().move_type() == MoveType::FreeMove);

        // PointToPosition: the three XYZ roles.
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(face_entities());
        input.define_as_point_to_position(
            MovePointEntity::BRepVertex(VertexId::new(0)),
            ValueInput::Real(1.0),
            ValueInput::Real(2.0),
            ValueInput::Real(3.0),
            false,
        );
        add_move(&mut comp, &input).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.x_distance().is_some());
        assert!(view.definition().unwrap().move_type() == MoveType::PointToPosition);

        // TranslateAlongEntity: one role ("Distance").
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_translate_along_entity(
            MoveLinearEntity::ConstructionAxis(ConstructionAxisId(ComponentId::NULL, 0)),
            ValueInput::Real(5.0),
        );
        add_move(&mut comp, &input).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.distance().is_some());
        assert_eq!(view.distance().unwrap().role(), "Distance");
    }

    #[test]
    fn direct_design_no_state_but_keeps_the_role_params() {
        let mut comp = Component::new_direct();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(2.0),
            ValueInput::Real(3.0),
            false,
        );
        let id = add_move(&mut comp, &input).unwrap();
        // §6.3: a direct feature has no state, so its state readbacks are null.
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert!(view.input_entities().is_none());
        assert!(view.definition().is_none());
        assert!(view.transform().is_none());
        // The role parameter exists on both design kinds (the shared add body
        // allocates it).
        assert!(view.x_distance().is_some());
        assert_eq!(view.x_distance().unwrap().role(), "XDistance");
        assert!(comp.feature(id).is_some());
    }

    #[test]
    fn gated_setters_need_rollback() {
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0));
        let id = add_move(&mut comp, &input).unwrap();

        // The marker is at the end: the feature is not rolled back, so the gated
        // setters fail with code 3 (§1.6) — the gate runs before the same-kind
        // validation.
        let mut mixed = entities();
        mixed.push(MoveEntity::BRepFace(FaceId::new(0)));
        let err = MoveFeature::set_input_entities(&mut comp, id, mixed.clone()).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        let err =
            MoveFeature::set_transform(&mut comp, id, MoveTransform::translation(2.0, 0.0, 0.0))
                .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);

        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        MoveFeature::set_transform(&mut comp, id, MoveTransform::translation(2.0, 0.0, 0.0))
            .unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            view.transform(),
            Some(MoveTransform::translation(2.0, 0.0, 0.0))
        );

        // The inputEntities setter: gate passed, then the same-kind validation
        // (a mixed list fails with code 3, the definition unchanged).
        let err = MoveFeature::set_input_entities(&mut comp, id, mixed.clone()).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
        MoveFeature::set_input_entities(&mut comp, id, face_entities()).unwrap();
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.input_entities(), Some(&face_entities()[..]));
    }

    #[test]
    fn transform_setter_fails_for_non_free_move() {
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            false,
        );
        let id = add_move(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        // The transform property fails for any other move type (§4.2).
        let err =
            MoveFeature::set_transform(&mut comp, id, MoveTransform::translation(1.0, 0.0, 0.0))
                .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument(_)));
    }

    #[test]
    fn redefine_replaces_the_move_type() {
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(2.0),
            ValueInput::Real(3.0),
            false,
        );
        let id = add_move(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        assert_eq!(
            MoveFeature::redefine_as_rotate(
                &mut comp,
                id,
                MoveLinearEntity::BRepEdge(EdgeId::new(0)),
                ValueInput::Real(0.25),
            ),
            Ok(true)
        );
        let view = MoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.definition().unwrap().move_type(), MoveType::Rotate);
        // The role parameters are NOT re-allocated (capture item): the XYZ
        // parameters remain, the rotate role is absent.
        assert!(view.x_distance().is_some());
        assert!(view.angle().is_none());
        // A non-orthogonal matrix fails the redefine.
        let scaled = MoveTransform::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ]);
        assert!(MoveFeature::redefine_as_free_move(&mut comp, id, scaled).is_err());
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let mut input = MoveFeatures::create_input2(entities());
        input.define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0));
        add_move(&mut comp, &input).unwrap();
        let mut input = MoveFeatures::create_input2(face_entities());
        input.define_as_free_move(MoveTransform::identity());
        add_move(&mut comp, &input).unwrap();

        let features = MoveFeatures::new(&comp);
        assert_eq!(features.count(), 2);
        let name = comp
            .feature(features.item(0).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(features.item_by_name(&name).is_some());
        assert!(features.item(2).is_err());
    }

    #[test]
    fn a_body_a_remove_has_removed_is_refused() {
        // §3.5: a body an active Remove has removed is absent from the end
        // of the Remove onward: add and the gated setter refuse it (code 3);
        // rolled back before the Remove it can be moved again.
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut input = MoveFeatures::create_input2(vec![
            MoveEntity::BRepBody(BodyId::new(1)),
            MoveEntity::BRepBody(gone),
        ]);
        input.define_as_free_move(MoveTransform::identity());
        let err = add_move(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);

        let mut ok = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(1))]);
        ok.define_as_free_move(MoveTransform::identity());
        let id = add_move(&mut comp, &ok).unwrap();
        comp.roll_to(id).unwrap();
        let err = MoveFeature::set_input_entities(&mut comp, id, vec![MoveEntity::BRepBody(gone)])
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_move(&mut comp, &input).is_ok());
    }
}
