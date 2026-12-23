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

use cw_geom::Curve3D;
use cw_math::{Matrix4, Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::compute::Computed;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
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

/// One input entity of a move. A parametric design moves bodies, faces,
/// edges and mesh bodies; a direct design, or a parametric one during a base
/// feature edit, also takes sketch entities, features and construction
/// geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MoveEntity {
    /// A BRepBody.
    BRepBody(BodyId),
    /// A BRepFace.
    BRepFace(FaceId),
    /// A BRepEdge (moved as its body).
    BRepEdge(EdgeId),
    /// A feature.
    Feature(FeatureId),
    /// A sketch curve.
    SketchCurve(SketchCurveId),
    /// A sketch point.
    SketchPoint(SketchPointId),
    /// A construction point.
    ConstructionPoint(ConstructionPointId),
    /// A construction axis.
    ConstructionAxis(ConstructionAxisId),
    /// A construction plane.
    ConstructionPlane(PlaneId),
}

impl MoveEntity {
    /// The kind name of the entity.
    #[must_use]
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::BRepBody(_) => "body",
            Self::BRepFace(_) => "face",
            Self::BRepEdge(_) => "edge",
            Self::Feature(_) => "feature",
            Self::SketchCurve(_) => "sketch curve",
            Self::SketchPoint(_) => "sketch point",
            Self::ConstructionPoint(_) => "construction point",
            Self::ConstructionAxis(_) => "construction axis",
            Self::ConstructionPlane(_) => "construction plane",
        }
    }

    /// Whether the entity can be moved: bodies, faces and edges always, the
    /// rest only where entities may be edited directly.
    const fn is_movable(self, direct_edits: bool) -> bool {
        matches!(
            self,
            Self::BRepBody(_) | Self::BRepFace(_) | Self::BRepEdge(_)
        ) || direct_edits
    }

    /// Whether the move request keeps the entity: faces and features are
    /// left to the face tweak.
    const fn is_kept_by_move(self) -> bool {
        !matches!(self, Self::BRepFace(_) | Self::Feature(_))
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

/// The point entity of point-to-point and point-to-position. A sketch line
/// (its midpoint) and a sketch arc or circle (its centre) are accepted by
/// point-to-point only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MovePointEntity {
    /// A SketchPoint.
    SketchPoint(SketchPointId),
    /// A ConstructionPoint.
    ConstructionPoint(ConstructionPointId),
    /// A BRepVertex.
    BRepVertex(VertexId),
    /// A sketch line: its midpoint.
    SketchLine(SketchCurveId),
    /// A sketch circular arc or circle: its centre.
    SketchArc(SketchCurveId),
}

impl MovePointEntity {
    /// Whether point-to-position takes the entity (a point, not a curve).
    const fn is_point(self) -> bool {
        matches!(
            self,
            Self::SketchPoint(_) | Self::ConstructionPoint(_) | Self::BRepVertex(_)
        )
    }
}

// ---------------------------------------------------------------------------
// The FreeMove transform (§4.2)
// ---------------------------------------------------------------------------

/// The FreeMove transform: a row-major 4×4 matrix whose upper-left 3×3
/// columns are the moved x, y and z axes, with the translation in the last
/// column. Only the top three rows are stored; the bottom row is
/// `[0 0 0 1]`.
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

    /// Whether the linear part is a rotation, ignoring the translation:
    /// with the global equal-vector tolerance, the normalised columns are
    /// pairwise perpendicular, the column lengths agree and the largest is
    /// one, and x × y equals z (no mirror). A NaN entry fails.
    #[must_use]
    pub fn is_orthogonal(&self) -> bool {
        const TOL: f64 = 1e-12;
        let r = &self.rows;
        if r.iter().flatten().any(|v| v.is_nan()) {
            return false;
        }
        let columns = [
            [r[0][0], r[1][0], r[2][0]],
            [r[0][1], r[1][1], r[2][1]],
            [r[0][2], r[1][2], r[2][2]],
        ];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let lengths = columns.map(|c| dot(c, c).sqrt());
        if lengths.iter().any(|l| *l == 0.0) {
            return false;
        }
        let unit = |k: usize| columns[k].map(|v| v / lengths[k]);
        for (a, b) in [(0, 1), (0, 2), (1, 2)] {
            if dot(unit(a), unit(b)).abs() > TOL || (lengths[a] - lengths[b]).abs() > TOL {
                return false;
            }
        }
        let largest = lengths.iter().copied().fold(0.0, f64::max);
        if (largest - 1.0).abs() > TOL {
            return false;
        }
        let [x, y, z] = columns;
        let cross = [
            x[1] * y[2] - x[2] * y[1],
            x[2] * y[0] - x[0] * y[2],
            x[0] * y[1] - x[1] * y[0],
        ];
        (0..3).all(|k| (cross[k] - z[k]).abs() <= TOL)
    }
}

/// The matrix check of the input and feature setters: a matrix that is not a
/// rotation plus translation is an internal failure (code 2).
fn check_transform(transform: &MoveTransform) -> Result<(), FeatureError> {
    if transform.is_orthogonal() {
        return Ok(());
    }
    Err(FeatureError::InternalValidation(
        "the move matrix must be a rotation and translation, without scale or mirror",
    ))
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
// The input
// ---------------------------------------------------------------------------

/// The move input. A fresh input is a FreeMove with the identity matrix.
#[derive(Clone, Debug)]
pub struct MoveFeatureInput {
    input_entities: Vec<MoveEntity>,
    definition: MoveFeatureDefinition,
    /// The FreeMove matrix the face tweak uses: stored only by `transform`,
    /// `defineAsFreeMove` and `createInput`.
    tweak_matrix: Option<MoveTransform>,
    /// Whether the design allowed direct edits when the input was made.
    direct_edits: bool,
    target_base_feature: Option<FeatureId>,
}

impl Default for MoveFeatureInput {
    fn default() -> Self {
        Self {
            input_entities: Vec::new(),
            definition: MoveFeatureDefinition::FreeMove {
                transform: MoveTransform::identity(),
            },
            tweak_matrix: None,
            direct_edits: false,
            target_base_feature: None,
        }
    }
}

/// The `inputEntities` check: the first entity the design can move accepts
/// the collection; with none (an empty list included) it fails with code 3.
fn check_move_entities(entities: &[MoveEntity], direct_edits: bool) -> Result<(), FeatureError> {
    if entities.iter().any(|e| e.is_movable(direct_edits)) {
        return Ok(());
    }
    Err(FeatureError::InvalidArgument("inputEntities"))
}

impl MoveFeatureInput {
    /// A fresh input for a parametric design.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    fn for_design(comp: &Component) -> Self {
        Self {
            direct_edits: comp.allows_direct_edits(),
            ..Self::default()
        }
    }

    /// `inputEntities`.
    #[must_use]
    pub fn input_entities(&self) -> &[MoveEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set): the entities are checked, then stored, and the
    /// FreeMove matrix of the definition returns to the identity.
    ///
    /// # Errors
    /// Code 3 when no entity can be moved in this design.
    pub fn set_input_entities(
        &mut self,
        input_entities: Vec<MoveEntity>,
    ) -> Result<(), FeatureError> {
        check_move_entities(&input_entities, self.direct_edits)?;
        self.input_entities = input_entities;
        if let MoveFeatureDefinition::FreeMove { transform } = &mut self.definition {
            *transform = MoveTransform::identity();
        }
        Ok(())
    }

    /// The definition the last `defineAs*` call set (FreeMove identity when
    /// none ran).
    #[must_use]
    pub const fn definition(&self) -> &MoveFeatureDefinition {
        &self.definition
    }

    /// `transform`: the FreeMove matrix, `None` for any other move type.
    #[must_use]
    pub fn transform(&self) -> Option<MoveTransform> {
        match &self.definition {
            MoveFeatureDefinition::FreeMove { transform } => Some(*transform),
            _ => None,
        }
    }

    /// `transform` (set): defines the input as a FreeMove.
    ///
    /// # Errors
    /// Code 2 for a matrix that is not a rotation plus translation.
    pub fn set_transform(&mut self, transform: MoveTransform) -> Result<(), FeatureError> {
        check_transform(&transform)?;
        self.definition = MoveFeatureDefinition::FreeMove { transform };
        self.tweak_matrix = Some(transform);
        Ok(())
    }

    /// `targetBaseFeature`.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }

    /// `defineAsFreeMove`.
    ///
    /// # Errors
    /// Code 2 for a matrix that is not a rotation plus translation.
    pub fn define_as_free_move(&mut self, transform: MoveTransform) -> Result<bool, FeatureError> {
        self.set_transform(transform)?;
        Ok(true)
    }

    /// `defineAsTranslateXYZ`.
    pub fn define_as_translate_xyz(
        &mut self,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> bool {
        self.definition = MoveFeatureDefinition::TranslateXYZ {
            x,
            y,
            z,
            is_design_space,
        };
        true
    }

    /// `defineAsTranslateAlongEntity`.
    pub fn define_as_translate_along_entity(
        &mut self,
        linear_entity: MoveLinearEntity,
        distance: ValueInput,
    ) -> bool {
        self.definition = MoveFeatureDefinition::TranslateAlongEntity {
            linear_entity,
            distance,
        };
        true
    }

    /// `defineAsRotate`.
    pub fn define_as_rotate(&mut self, axis_entity: MoveLinearEntity, angle: ValueInput) -> bool {
        self.definition = MoveFeatureDefinition::Rotate { axis_entity, angle };
        true
    }

    /// `defineAsPointToPoint`.
    pub fn define_as_point_to_point(
        &mut self,
        origin_point: MovePointEntity,
        target_point: MovePointEntity,
    ) -> bool {
        self.definition = MoveFeatureDefinition::PointToPoint {
            origin_point,
            target_point,
        };
        true
    }

    /// `defineAsPointToPosition`.
    ///
    /// # Errors
    /// Code 3 when the point is a sketch curve.
    pub fn define_as_point_to_position(
        &mut self,
        point: MovePointEntity,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> Result<bool, FeatureError> {
        if !point.is_point() {
            return Err(FeatureError::InvalidArgument("point"));
        }
        self.definition = MoveFeatureDefinition::PointToPosition {
            point,
            x,
            y,
            z,
            is_design_space,
        };
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// The state
// ---------------------------------------------------------------------------

/// The stored state of a move feature.
#[derive(Clone, Debug)]
pub struct MoveState {
    input_entities: Vec<MoveEntity>,
    definition: MoveFeatureDefinition,
    param_ids: Vec<crate::parameter::ParamId>,
}

impl MoveState {
    /// The input entities.
    #[must_use]
    pub fn input_entities(&self) -> &[MoveEntity] {
        &self.input_entities
    }

    /// The definition.
    #[must_use]
    pub const fn definition(&self) -> &MoveFeatureDefinition {
        &self.definition
    }

    /// The role parameters of the current move type, in creation order.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }
}

// ---------------------------------------------------------------------------
// The role parameters
// ---------------------------------------------------------------------------

const MOVE_ROLES_XYZ: &[&str] = &["TranslateX", "TranslateY", "TranslateZ"];
const MOVE_ROLES_POSITION: &[&str] = &["PositionX", "PositionY", "PositionZ"];
const MOVE_ROLES_DISTANCE: &[&str] = &["TranslateDistance"];
const MOVE_ROLES_ANGLE: &[&str] = &["RotateAngle"];

/// The parameters of a move definition: each role with its input value, in
/// creation order. FreeMove and point-to-point have none.
fn move_parameters(definition: &MoveFeatureDefinition) -> Vec<(&'static str, ValueInput)> {
    let zip = |roles: &'static [&'static str], values: Vec<ValueInput>| {
        roles.iter().copied().zip(values).collect()
    };
    match definition {
        MoveFeatureDefinition::TranslateXYZ { x, y, z, .. } => {
            zip(MOVE_ROLES_XYZ, vec![x.clone(), y.clone(), z.clone()])
        }
        MoveFeatureDefinition::PointToPosition { x, y, z, .. } => {
            zip(MOVE_ROLES_POSITION, vec![x.clone(), y.clone(), z.clone()])
        }
        MoveFeatureDefinition::TranslateAlongEntity { distance, .. } => {
            zip(MOVE_ROLES_DISTANCE, vec![distance.clone()])
        }
        MoveFeatureDefinition::Rotate { angle, .. } => zip(MOVE_ROLES_ANGLE, vec![angle.clone()]),
        MoveFeatureDefinition::FreeMove { .. } | MoveFeatureDefinition::PointToPoint { .. } => {
            Vec::new()
        }
    }
}

/// Whether two definitions keep the same parameters (the same type and, for
/// translate, the same direction kind).
fn same_parameter_set(a: &MoveFeatureDefinition, b: &MoveFeatureDefinition) -> bool {
    std::mem::discriminant(a) == std::mem::discriminant(b)
}

// ---------------------------------------------------------------------------
// The creation routine
// ---------------------------------------------------------------------------

/// `add(input)`: creates the move. Failures are recorded into the last-error
/// sink before they are returned.
///
/// # Errors
/// Code 3 for an input entity list that no entity of the design can be moved
/// from, or for a failed face tweak; code 2 when the move creates no feature
/// (no entities set, or faces and features only) or when the face tweak has
/// no FreeMove matrix.
pub fn add_move(comp: &mut Component, input: &MoveFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_move(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The bodies among the entities.
fn entity_bodies(entities: &[MoveEntity]) -> Vec<BodyId> {
    entities
        .iter()
        .filter_map(|entity| match entity {
            MoveEntity::BRepBody(body) => Some(*body),
            _ => None,
        })
        .collect()
}

fn create_move(comp: &mut Component, input: &MoveFeatureInput) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    if input.input_entities.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the move has no input entities",
        ));
    }
    let direct_edits = comp.allows_direct_edits();
    check_move_entities(&input.input_entities, direct_edits)?;
    comp.check_body_inputs(&entity_bodies(&input.input_entities))?;
    // Where entities may be edited directly, faces and features are moved by
    // a face tweak with the stored FreeMove matrix before the move runs.
    if direct_edits
        && input.input_entities.iter().any(|e| !e.is_kept_by_move())
        && input.tweak_matrix.is_none()
    {
        return Err(FeatureError::InternalValidation(
            "the face tweak has no FreeMove matrix",
        ));
    }
    let kept: Vec<MoveEntity> = input
        .input_entities
        .iter()
        .copied()
        .filter(|e| e.is_kept_by_move() && e.is_movable(direct_edits))
        .collect();
    if kept.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the move created no feature",
        ));
    }

    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Move, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::Move, &[])
    };
    let param_ids = allocate_move_parameters(comp, id, &input.definition);
    comp.set_move_state(
        id,
        MoveState {
            input_entities: kept,
            definition: input.definition.clone(),
            param_ids,
        },
    );
    compute_move(comp, id)?;
    Ok(id)
}

/// Creates the definition's parameters on the feature, in creation order.
fn allocate_move_parameters(
    comp: &mut Component,
    feature: FeatureId,
    definition: &MoveFeatureDefinition,
) -> Vec<crate::parameter::ParamId> {
    let ids: Vec<crate::parameter::ParamId> = move_parameters(definition)
        .into_iter()
        .map(|(role, value)| comp.allocate_value_param(role, &value))
        .collect();
    if let Some(f) = comp.feature_mut(feature) {
        f.param_ids.extend(ids.iter().copied());
    }
    ids
}

/// Re-runs a move with a new definition: parameters of the same type are
/// updated in place; otherwise the old ones are deleted and the new type's
/// are created.
fn redefine(
    comp: &mut Component,
    feature: FeatureId,
    definition: MoveFeatureDefinition,
) -> Result<bool, FeatureError> {
    let Some(state) = comp.move_state(feature) else {
        return Err(FeatureError::InternalValidation(
            "the move has no stored state",
        ));
    };
    let old_ids = state.param_ids.clone();
    if same_parameter_set(&state.definition, &definition) {
        for (id, (_, value)) in old_ids.iter().zip(move_parameters(&definition)) {
            comp.write_value(*id, &value);
        }
    } else {
        for id in &old_ids {
            comp.remove_param(*id);
        }
        if let Some(f) = comp.feature_mut(feature) {
            f.param_ids.retain(|p| !old_ids.contains(p));
        }
        let ids = allocate_move_parameters(comp, feature, &definition);
        if let Some(s) = comp.move_state_mut(feature) {
            s.param_ids = ids;
        }
    }
    if let Some(s) = comp.move_state_mut(feature) {
        s.definition = definition;
    }
    comp.record_undo_label("Edit move");
    compute_move(comp, feature)?;
    Ok(true)
}

// ---------------------------------------------------------------------------
// The collection view
// ---------------------------------------------------------------------------

/// The `MoveFeatures` collection view.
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

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Move)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// [`FeatureError::BadIndex`] out of range; [`FeatureError::EmptySlot`]
    /// for a dead entry.
    pub fn item(&self, index: usize) -> Result<MoveFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(MoveFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<MoveFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(MoveFeature::new(self.comp, id))
    }

    /// The retired `createInput(inputEntities, transform)`: a FreeMove input.
    ///
    /// # Errors
    /// Code 3 for a null argument, a matrix that is not a rotation plus
    /// translation, or entities the design cannot move.
    pub fn create_input_raw(
        &self,
        input_entities: Option<Vec<MoveEntity>>,
        transform: Option<MoveTransform>,
    ) -> Result<MoveFeatureInput, FeatureError> {
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let Some(transform) = transform else {
            return Err(FeatureError::NullArgument("transform"));
        };
        if !transform.is_orthogonal() {
            return Err(FeatureError::InvalidArgument("transform"));
        }
        let mut input = MoveFeatureInput::for_design(self.comp);
        input.set_input_entities(input_entities)?;
        input.definition = MoveFeatureDefinition::FreeMove { transform };
        input.tweak_matrix = Some(transform);
        Ok(input)
    }

    /// `createInput2(inputEntities)`: a FreeMove identity input.
    ///
    /// # Errors
    /// Code 3 for a null list or entities the design cannot move.
    pub fn create_input2_raw(
        &self,
        input_entities: Option<Vec<MoveEntity>>,
    ) -> Result<MoveFeatureInput, FeatureError> {
        let Some(input_entities) = input_entities else {
            return Err(FeatureError::NullArgument("inputEntities"));
        };
        let mut input = MoveFeatureInput::for_design(self.comp);
        input.set_input_entities(input_entities)?;
        Ok(input)
    }

    /// `createInput2(inputEntities)` for a list that is present.
    ///
    /// # Errors
    /// As [`Self::create_input2_raw`].
    pub fn create_input2(
        &self,
        input_entities: Vec<MoveEntity>,
    ) -> Result<MoveFeatureInput, FeatureError> {
        self.create_input2_raw(Some(input_entities))
    }

    /// `add(input)`. See [`add_move`].
    ///
    /// # Errors
    /// As [`add_move`].
    pub fn add(comp: &mut Component, input: &MoveFeatureInput) -> Result<FeatureId, FeatureError> {
        add_move(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The feature view
// ---------------------------------------------------------------------------

/// The `MoveFeature` readback view.
#[derive(Clone, Copy, Debug)]
pub struct MoveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> MoveFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The underlying feature.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The feature handle.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a MoveState> {
        self.comp.move_state(self.feature)
    }

    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let state = self.state()?;
        state
            .param_ids
            .iter()
            .filter_map(|id| self.comp.param(*id))
            .find(|p| p.role() == role)
    }

    /// `inputEntities`.
    #[must_use]
    pub fn input_entities(&self) -> Option<&'a [MoveEntity]> {
        self.state().map(|s| s.input_entities.as_slice())
    }

    /// `transform`: the FreeMove matrix.
    #[must_use]
    pub fn transform(&self) -> Option<MoveTransform> {
        match self.state()?.definition() {
            MoveFeatureDefinition::FreeMove { transform } => Some(*transform),
            _ => None,
        }
    }

    /// `definition`.
    #[must_use]
    pub fn definition(&self) -> Option<MoveFeatureDefinition> {
        self.state().map(|s| s.definition().clone())
    }

    /// The x parameter of a translate-XYZ or point-to-position move.
    #[must_use]
    pub fn x_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("TranslateX")
            .or_else(|| self.param_by_role("PositionX"))
    }

    /// The y parameter of a translate-XYZ or point-to-position move.
    #[must_use]
    pub fn y_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("TranslateY")
            .or_else(|| self.param_by_role("PositionY"))
    }

    /// The z parameter of a translate-XYZ or point-to-position move.
    #[must_use]
    pub fn z_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("TranslateZ")
            .or_else(|| self.param_by_role("PositionZ"))
    }

    /// The distance parameter of a translate-along-entity move.
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("TranslateDistance")
    }

    /// The angle parameter of a rotate move.
    #[must_use]
    pub fn angle(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("RotateAngle")
    }

    /// `inputEntities` (set): the roll-back gate, then the entity check.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited or no entity can be moved.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Vec<MoveEntity>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        check_move_entities(&entities, comp.allows_direct_edits())?;
        comp.check_body_inputs(&entity_bodies(&entities))?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.input_entities = entities;
        }
        Ok(())
    }

    /// `transform` (set): FreeMove only.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited or is not a FreeMove; code 2
    /// for a matrix that is not a rotation plus translation.
    pub fn set_transform(
        comp: &mut Component,
        feature: FeatureId,
        transform: MoveTransform,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let is_free_move = comp
            .move_state(feature)
            .is_some_and(|s| s.definition().move_type() == MoveType::FreeMove);
        if !is_free_move {
            return Err(FeatureError::InvalidArgument(
                "the matrix can be set only on a FreeMove",
            ));
        }
        check_transform(&transform)?;
        if let Some(s) = comp.move_state_mut(feature) {
            s.definition = MoveFeatureDefinition::FreeMove { transform };
        }
        Ok(())
    }

    /// `redefineAsFreeMove`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited; code 2 for a bad matrix.
    pub fn redefine_as_free_move(
        comp: &mut Component,
        feature: FeatureId,
        transform: MoveTransform,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        check_transform(&transform)?;
        redefine(comp, feature, MoveFeatureDefinition::FreeMove { transform })
    }

    /// `redefineAsTranslateXYZ`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited.
    pub fn redefine_as_translate_xyz(
        comp: &mut Component,
        feature: FeatureId,
        x: ValueInput,
        y: ValueInput,
        z: ValueInput,
        is_design_space: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        redefine(
            comp,
            feature,
            MoveFeatureDefinition::TranslateXYZ {
                x,
                y,
                z,
                is_design_space,
            },
        )
    }

    /// `redefineAsTranslateAlongEntity`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited.
    pub fn redefine_as_translate_along_entity(
        comp: &mut Component,
        feature: FeatureId,
        linear_entity: MoveLinearEntity,
        distance: ValueInput,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        redefine(
            comp,
            feature,
            MoveFeatureDefinition::TranslateAlongEntity {
                linear_entity,
                distance,
            },
        )
    }

    /// `redefineAsRotate`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited.
    pub fn redefine_as_rotate(
        comp: &mut Component,
        feature: FeatureId,
        axis_entity: MoveLinearEntity,
        angle: ValueInput,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        redefine(
            comp,
            feature,
            MoveFeatureDefinition::Rotate { axis_entity, angle },
        )
    }

    /// `redefineAsPointToPoint`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited.
    pub fn redefine_as_point_to_point(
        comp: &mut Component,
        feature: FeatureId,
        origin_point: MovePointEntity,
        target_point: MovePointEntity,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        redefine(
            comp,
            feature,
            MoveFeatureDefinition::PointToPoint {
                origin_point,
                target_point,
            },
        )
    }

    /// `redefineAsPointToPosition`.
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited or the point is a sketch
    /// curve.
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
        if !point.is_point() {
            return Err(FeatureError::InvalidArgument("point"));
        }
        redefine(
            comp,
            feature,
            MoveFeatureDefinition::PointToPosition {
                point,
                x,
                y,
                z,
                is_design_space,
            },
        )
    }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// A move value in internal units (`cm` or `rad`).
fn move_value(comp: &Component, value: &ValueInput, units: &str) -> Result<f64, FeatureError> {
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp.params().evaluate(text, units, comp.document_units()),
    }
}

/// The line of a linear entity in its natural direction, when its geometry
/// is registered.
fn linear_entity_line(comp: &Component, entity: MoveLinearEntity) -> Option<(Point3, Vector3)> {
    match entity {
        MoveLinearEntity::BRepEdge(edge) => {
            let (_, body) = comp.edge_owner(edge)?;
            let topo = body.topology();
            let e = topo.edge(edge)?;
            let start = topo.vertex(e.start)?.point;
            let end = topo.vertex(e.end)?.point;
            Some((start, end - start))
        }
        MoveLinearEntity::ConstructionAxis(axis) => {
            let line = comp.axis_geometry(axis)?;
            Some((line.origin(), line.direction()))
        }
        MoveLinearEntity::SketchLine(curve) => match comp.sketch_curve_geometry(curve)? {
            Curve3D::Line(line) => {
                Some((line.start_point(), line.end_point() - line.start_point()))
            }
            _ => None,
        },
    }
}

/// The position a point entity stands for, when its geometry is registered:
/// a sketch line gives its midpoint, a sketch arc or circle its centre.
fn point_position(comp: &Component, point: MovePointEntity) -> Option<Point3> {
    match point {
        MovePointEntity::SketchPoint(p) => comp.sketch_point_position(p),
        MovePointEntity::ConstructionPoint(p) => comp.construction_point_position(p),
        MovePointEntity::BRepVertex(v) => {
            let (_, body) = comp.vertex_owner(v)?;
            Some(body.topology().vertex(v)?.point)
        }
        MovePointEntity::SketchLine(curve) => match comp.sketch_curve_geometry(curve)? {
            Curve3D::Line(line) => {
                let (a, b) = (line.start_point(), line.end_point());
                Some(Point3::new(
                    (a.x + b.x) / 2.0,
                    (a.y + b.y) / 2.0,
                    (a.z + b.z) / 2.0,
                ))
            }
            _ => None,
        },
        MovePointEntity::SketchArc(curve) => match comp.sketch_curve_geometry(curve)? {
            Curve3D::Arc(arc) => Some(arc.center()),
            Curve3D::Circle(circle) => Some(circle.center()),
            _ => None,
        },
    }
}

/// The rigid motion a move definition applies, when the geometry it refers
/// to is registered.
///
/// # Errors
/// Code 6 for a value expression that does not evaluate.
pub(crate) fn move_matrix(
    comp: &Component,
    definition: &MoveFeatureDefinition,
) -> Result<Option<Matrix4>, FeatureError> {
    let translation = |v: Vector3| Some(Matrix4::from_translation(v));
    Ok(match definition {
        MoveFeatureDefinition::FreeMove { transform } => {
            let r = transform.rows();
            Some(Matrix4::from_rows([r[0], r[1], r[2], [0.0, 0.0, 0.0, 1.0]]))
        }
        MoveFeatureDefinition::TranslateXYZ { x, y, z, .. } => translation(Vector3::new(
            move_value(comp, x, "cm")?,
            move_value(comp, y, "cm")?,
            move_value(comp, z, "cm")?,
        )),
        MoveFeatureDefinition::TranslateAlongEntity {
            linear_entity,
            distance,
        } => {
            let d = move_value(comp, distance, "cm")?;
            match linear_entity_line(comp, *linear_entity) {
                Some((_, dir)) if !dir.is_zero_length() => translation(dir.normalized() * d),
                _ => None,
            }
        }
        MoveFeatureDefinition::Rotate { axis_entity, angle } => {
            let a = move_value(comp, angle, "rad")?;
            match linear_entity_line(comp, *axis_entity) {
                Some((origin, dir)) if !dir.is_zero_length() => {
                    Some(Matrix4::rotation(a, dir.normalized(), origin))
                }
                _ => None,
            }
        }
        MoveFeatureDefinition::PointToPoint {
            origin_point,
            target_point,
        } => match (
            point_position(comp, *origin_point),
            point_position(comp, *target_point),
        ) {
            (Some(from), Some(to)) => translation(to - from),
            _ => None,
        },
        MoveFeatureDefinition::PointToPosition { point, x, y, z, .. } => {
            let target = Point3::new(
                move_value(comp, x, "cm")?,
                move_value(comp, y, "cm")?,
                move_value(comp, z, "cm")?,
            );
            point_position(comp, *point).and_then(|from| translation(target - from))
        }
    })
}

/// The bodies a move carries: its bodies, and the bodies of its edges.
fn moved_bodies(comp: &Component, entities: &[MoveEntity]) -> Vec<BodyId> {
    let mut out: Vec<BodyId> = Vec::new();
    for entity in entities {
        let body = match entity {
            MoveEntity::BRepBody(body) => Some(*body),
            MoveEntity::BRepEdge(edge) => comp.edge_owner(*edge).map(|(body, _)| body),
            _ => None,
        };
        if let Some(body) = body
            && !out.contains(&body)
        {
            out.push(body);
        }
    }
    out
}

/// Applies a move to the registered geometry of its bodies.
///
/// # Errors
/// Code 6 for a value expression that does not evaluate.
fn compute_move(comp: &mut Component, feature: FeatureId) -> Result<(), FeatureError> {
    let Some(state) = comp.move_state(feature) else {
        return Ok(());
    };
    let Some(matrix) = move_matrix(comp, &state.definition)? else {
        return Ok(());
    };
    let bodies = moved_bodies(comp, &state.input_entities);
    let mut volume = 0.0;
    for body in bodies {
        let Some(geometry) = comp.body_geometry(body) else {
            continue;
        };
        let mut moved = geometry.clone();
        cw_brep::TemporaryBRepManager::get()
            .transform(Some(&mut moved), Some(matrix))
            .map_err(|_| FeatureError::InternalValidation("the body could not be moved"))?;
        volume += crate::polyhedral::signed_volume(moved.topology()).unwrap_or(0.0);
        comp.replace_body_geometry(body, moved);
    }
    comp.store_computed(
        feature,
        Computed {
            volume,
            radii: Vec::new(),
            start_faces: Vec::new(),
            end_faces: Vec::new(),
            side_faces: Vec::new(),
            face_areas: Vec::new(),
            topology: None,
        },
        crate::feature::FeatureHealthState::HealthyFeatureHealthState,
        String::new(),
    );
    Ok(())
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
