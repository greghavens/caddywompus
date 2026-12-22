//! The creation input of an arrange feature: the definition (solver, copies, 2D global
//! settings), the components and the one envelope input.
//!
//! Setter validation follows the API layer: null arguments and solver mismatches fail with
//! code 3, and the members gated by the advanced-arrange entitlement fail with code 3 when
//! it is off. The entitlement is a local configuration switch here, passed when the input is
//! created. Value ranges of lengths and spacings are not checked at set time; they surface
//! when the feature is added or computed (`UNCERTAIN.md` U-ARR-18).

use cw_features::ValueInput;
use cw_math::Vector3;

use super::ArrangeHost;
use crate::enums::{ArrangePriority, ArrangeRotationType, ArrangeSolverType};
use crate::error::{ApiError, ApiResult};
use crate::host::{EntityRef, OccurrencePath};

/// The default of the envelope input's partial-arrange flag (`UNCERTAIN.md` U-ARR-4).
pub const DEFAULT_PARTIAL_ARRANGE: bool = false;
/// The default frame width, object spacing and placement clearance, cm (`UNCERTAIN.md`
/// U-ARR-4).
pub const DEFAULT_CLEARANCE: f64 = 0.0;
/// The default gap between successive sheets, cm (`UNCERTAIN.md` U-ARR-4).
pub const DEFAULT_ENVELOPE_SPACING: f64 = 0.0;

fn is_2d(solver: ArrangeSolverType) -> bool {
    solver != ArrangeSolverType::Box3D
}

fn require_value(value: Option<ValueInput>, what: &str) -> ApiResult<ValueInput> {
    value.ok_or_else(|| ApiError::bad_call(format!("{what} needs a value")))
}

/// `ArrangeDefinitionInput` with the 2D members of `ArrangeDefinition2DInput`. The 3D
/// definition has no members beyond the base; its 2D members fail with code 3.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeDefinitionInput {
    solver: ArrangeSolverType,
    advanced: bool,
    is_create_copies: bool,
    global_rotation: ArrangeRotationType,
    global_quantity: ValueInput,
    is_global_direction_face_up: bool,
    is_part_in_part_allowed: bool,
    grain_direction: ValueInput,
}

impl ArrangeDefinitionInput {
    fn new(solver: ArrangeSolverType, advanced: bool) -> Self {
        Self {
            solver,
            advanced,
            is_create_copies: true,
            global_rotation: ArrangeRotationType::AllRotations,
            global_quantity: ValueInput::Real(1.0),
            is_global_direction_face_up: true,
            is_part_in_part_allowed: true,
            grain_direction: ValueInput::Real(0.0),
        }
    }

    fn require_2d(&self) -> ApiResult<()> {
        if is_2d(self.solver) {
            Ok(())
        } else {
            Err(ApiError::bad_call(
                "this member belongs to the 2D definition",
            ))
        }
    }

    /// `solverType`.
    #[must_use]
    pub const fn solver_type(&self) -> ArrangeSolverType {
        self.solver
    }

    /// `isCreateCopies`: true creates copies, false moves the original occurrences.
    #[must_use]
    pub const fn is_create_copies(&self) -> bool {
        self.is_create_copies
    }

    /// `globalRotation` (2D).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn global_rotation(&self) -> ApiResult<ArrangeRotationType> {
        self.require_2d()?;
        Ok(self.global_rotation)
    }

    /// `globalRotation` (set, 2D). `GlobalArrangeRotationType` names the global setting
    /// itself and is refused here (`UNCERTAIN.md` U-ARR-3).
    ///
    /// # Errors
    /// Code 3 on a 3D definition or for the global rotation type.
    pub fn set_global_rotation(&mut self, rotation: ArrangeRotationType) -> ApiResult<()> {
        self.require_2d()?;
        if rotation == ArrangeRotationType::Global {
            return Err(ApiError::bad_call(
                "the global rotation cannot refer to itself",
            ));
        }
        self.global_rotation = rotation;
        Ok(())
    }

    /// `globalQuantity` (2D).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn global_quantity(&self) -> ApiResult<&ValueInput> {
        self.require_2d()?;
        Ok(&self.global_quantity)
    }

    /// `globalQuantity` (set, 2D): needs the entitlement, then a value.
    ///
    /// # Errors
    /// Code 3 on a 3D definition, without the entitlement, or for a null value.
    pub fn set_global_quantity(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
        self.require_2d()?;
        if !self.advanced {
            return Err(ApiError::bad_call(
                "the global quantity needs advanced arrange",
            ));
        }
        self.global_quantity = require_value(value, "the global quantity")?;
        Ok(())
    }

    /// `isGlobalDirectionFaceUp` (2D).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn is_global_direction_face_up(&self) -> ApiResult<bool> {
        self.require_2d()?;
        Ok(self.is_global_direction_face_up)
    }

    /// `isGlobalDirectionFaceUp` (set, 2D).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn set_is_global_direction_face_up(&mut self, value: bool) -> ApiResult<()> {
        self.require_2d()?;
        self.is_global_direction_face_up = value;
        Ok(())
    }

    /// `isPartInPartAllowed` (2D; used by the true-shape solver only).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn is_part_in_part_allowed(&self) -> ApiResult<bool> {
        self.require_2d()?;
        Ok(self.is_part_in_part_allowed)
    }

    /// `isPartInPartAllowed` (set, 2D).
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn set_is_part_in_part_allowed(&mut self, value: bool) -> ApiResult<()> {
        self.require_2d()?;
        self.is_part_in_part_allowed = value;
        Ok(())
    }

    /// `grainDirection` (2D): a real is radians, a string is a degree expression.
    ///
    /// # Errors
    /// Code 3 on a 3D definition.
    pub fn grain_direction(&self) -> ApiResult<&ValueInput> {
        self.require_2d()?;
        Ok(&self.grain_direction)
    }

    /// `grainDirection` (set, 2D): needs the entitlement, then a value.
    ///
    /// # Errors
    /// Code 3 on a 3D definition, without the entitlement, or for a null value.
    pub fn set_grain_direction(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
        self.require_2d()?;
        if !self.advanced {
            return Err(ApiError::bad_call(
                "the grain direction needs advanced arrange",
            ));
        }
        self.grain_direction = require_value(value, "the grain direction")?;
        Ok(())
    }
}

/// Identifies one envelope input object; it stops being valid once another `set*Envelope`
/// call succeeds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct EnvelopeHandle(u64);

/// The kind-specific part of an envelope input.
#[derive(Clone, Debug, PartialEq)]
pub enum EnvelopeInputKind {
    /// `Arrange2DPlaneEnvelopeInput`: a rectangle on a construction plane, possibly
    /// repeated as several sheets.
    Plane {
        /// The construction plane.
        plane: EntityRef,
        /// Length along the plane X.
        length: ValueInput,
        /// Width along the plane Y.
        width: ValueInput,
        /// Offset of the rectangle along the plane X.
        origin_x_offset: ValueInput,
        /// Offset of the rectangle along the plane Y.
        origin_y_offset: ValueInput,
        /// Number of sheets; −1 is unlimited.
        quantity: ValueInput,
        /// Gap between successive sheets.
        envelope_spacing: ValueInput,
    },
    /// `Arrange2DProfileOrFaceEnvelopeInput`: one envelope per profile or planar face.
    ProfileOrFace {
        /// The profiles and faces.
        profiles_or_faces: Vec<EntityRef>,
    },
    /// `Arrange3DEnvelopeInput`: a box standing on a construction plane.
    Box3D {
        /// The construction plane.
        plane: EntityRef,
        /// Extent along the plane X.
        length: ValueInput,
        /// Extent along the plane Y.
        width: ValueInput,
        /// Extent along the plane normal.
        height: ValueInput,
        /// Offset along the plane X.
        origin_x_offset: ValueInput,
        /// Offset along the plane Y.
        origin_y_offset: ValueInput,
        /// Clearance below the top of the box.
        ceiling_clearance: ValueInput,
    },
}

/// `ArrangeEnvelopeInput` with its 2D (`isFlipped`) and kind-specific members.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeEnvelopeInput {
    handle: EnvelopeHandle,
    advanced: bool,
    pub(crate) kind: EnvelopeInputKind,
    is_partial_arrange_allowed: bool,
    placement_clearance: ValueInput,
    frame_width: ValueInput,
    object_spacing: ValueInput,
    is_flipped: bool,
}

macro_rules! value_member {
    ($get:ident, $set:ident, $field:ident, $what:literal) => {
        #[doc = concat!("`", $what, "`.")]
        #[must_use]
        pub const fn $get(&self) -> &ValueInput {
            &self.$field
        }

        #[doc = concat!("`", $what, "` (set). Any value is stored; ranges are checked at add.")]
        ///
        /// # Errors
        /// Code 3 for a null value.
        pub fn $set(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
            self.$field = require_value(value, $what)?;
            Ok(())
        }
    };
}

macro_rules! kind_member {
    ($get:ident, $set:ident, $what:literal, $($variant:ident)|+ => $field:ident) => {
        #[doc = concat!("`", $what, "`.")]
        ///
        /// # Errors
        /// Code 3 when this envelope kind has no such member.
        pub fn $get(&self) -> ApiResult<&ValueInput> {
            match &self.kind {
                $(EnvelopeInputKind::$variant { $field, .. })|+ => Ok($field),
                #[allow(unreachable_patterns)]
                _ => Err(ApiError::bad_call(concat!("this envelope has no ", $what))),
            }
        }

        #[doc = concat!("`", $what, "` (set). Any value is stored; ranges are checked at add.")]
        ///
        /// # Errors
        /// Code 3 when this envelope kind has no such member or for a null value.
        pub fn $set(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
            match &mut self.kind {
                $(EnvelopeInputKind::$variant { $field, .. })|+ => {
                    *$field = require_value(value, $what)?;
                    Ok(())
                }
                #[allow(unreachable_patterns)]
                _ => Err(ApiError::bad_call(concat!("this envelope has no ", $what))),
            }
        }
    };
}

impl ArrangeEnvelopeInput {
    fn new(handle: EnvelopeHandle, advanced: bool, kind: EnvelopeInputKind) -> Self {
        Self {
            handle,
            advanced,
            kind,
            is_partial_arrange_allowed: DEFAULT_PARTIAL_ARRANGE,
            placement_clearance: ValueInput::Real(DEFAULT_CLEARANCE),
            frame_width: ValueInput::Real(DEFAULT_CLEARANCE),
            object_spacing: ValueInput::Real(DEFAULT_CLEARANCE),
            is_flipped: false,
        }
    }

    /// The handle of this envelope input.
    #[must_use]
    pub const fn handle(&self) -> EnvelopeHandle {
        self.handle
    }

    /// The kind-specific members.
    #[must_use]
    pub const fn kind(&self) -> &EnvelopeInputKind {
        &self.kind
    }

    /// `isPartialArrangeAllowed`: produce a result even when not every part fits.
    #[must_use]
    pub const fn is_partial_arrange_allowed(&self) -> bool {
        self.is_partial_arrange_allowed
    }

    /// `isPartialArrangeAllowed` (set).
    pub fn set_is_partial_arrange_allowed(&mut self, value: bool) {
        self.is_partial_arrange_allowed = value;
    }

    value_member!(
        placement_clearance,
        set_placement_clearance,
        placement_clearance,
        "placementClearance"
    );
    value_member!(frame_width, set_frame_width, frame_width, "frameWidth");
    value_member!(
        object_spacing,
        set_object_spacing,
        object_spacing,
        "objectSpacing"
    );

    /// `isFlipped` (2D envelopes): arrange on the other side of the plane, profile or face.
    ///
    /// # Errors
    /// Code 3 on a 3D envelope.
    pub fn is_flipped(&self) -> ApiResult<bool> {
        match self.kind {
            EnvelopeInputKind::Box3D { .. } => Err(ApiError::bad_call("a 3D envelope cannot flip")),
            _ => Ok(self.is_flipped),
        }
    }

    /// `isFlipped` (set, 2D envelopes).
    ///
    /// # Errors
    /// Code 3 on a 3D envelope.
    pub fn set_is_flipped(&mut self, value: bool) -> ApiResult<()> {
        match self.kind {
            EnvelopeInputKind::Box3D { .. } => Err(ApiError::bad_call("a 3D envelope cannot flip")),
            _ => {
                self.is_flipped = value;
                Ok(())
            }
        }
    }

    /// `plane` of a plane or 3D envelope.
    ///
    /// # Errors
    /// Code 3 on a profile/face envelope.
    pub fn plane(&self) -> ApiResult<&EntityRef> {
        match &self.kind {
            EnvelopeInputKind::Plane { plane, .. } | EnvelopeInputKind::Box3D { plane, .. } => {
                Ok(plane)
            }
            EnvelopeInputKind::ProfileOrFace { .. } => {
                Err(ApiError::bad_call("this envelope has no plane"))
            }
        }
    }

    /// `plane` (set) of a plane or 3D envelope.
    ///
    /// # Errors
    /// Code 3 for a null or invalid plane, or on a profile/face envelope.
    pub fn set_plane(&mut self, host: &dyn ArrangeHost, value: Option<EntityRef>) -> ApiResult<()> {
        let value = value.ok_or_else(|| ApiError::bad_call("the plane needs a value"))?;
        if !host.is_construction_plane(&value) {
            return Err(ApiError::bad_call(
                "the plane is not a valid construction plane",
            ));
        }
        match &mut self.kind {
            EnvelopeInputKind::Plane { plane, .. } | EnvelopeInputKind::Box3D { plane, .. } => {
                *plane = value;
                Ok(())
            }
            EnvelopeInputKind::ProfileOrFace { .. } => {
                Err(ApiError::bad_call("this envelope has no plane"))
            }
        }
    }

    kind_member!(length, set_length, "length", Plane | Box3D => length);
    kind_member!(width, set_width, "width", Plane | Box3D => width);
    kind_member!(height, set_height, "height", Box3D => height);
    kind_member!(origin_x_offset, set_origin_x_offset, "originXOffset", Plane | Box3D => origin_x_offset);
    kind_member!(origin_y_offset, set_origin_y_offset, "originYOffset", Plane | Box3D => origin_y_offset);
    kind_member!(ceiling_clearance, set_ceiling_clearance, "ceilingClearance", Box3D => ceiling_clearance);

    /// `quantity` of a plane envelope: the number of sheets, −1 unlimited.
    ///
    /// # Errors
    /// Code 3 on another envelope kind.
    pub fn quantity(&self) -> ApiResult<&ValueInput> {
        match &self.kind {
            EnvelopeInputKind::Plane { quantity, .. } => Ok(quantity),
            _ => Err(ApiError::bad_call("this envelope has no quantity")),
        }
    }

    /// `quantity` (set). Without the entitlement a real value above 1 is refused (checked
    /// before the null check); an expression is not evaluated here.
    ///
    /// # Errors
    /// Code 3 on another envelope kind, above 1 without the entitlement, or for null.
    pub fn set_quantity(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
        let advanced = self.advanced;
        match &mut self.kind {
            EnvelopeInputKind::Plane { quantity, .. } => {
                if !advanced
                    && let Some(ValueInput::Real(v)) = &value
                    && *v > 1.0
                {
                    return Err(ApiError::bad_call(
                        "more than one sheet needs advanced arrange",
                    ));
                }
                *quantity = require_value(value, "quantity")?;
                Ok(())
            }
            _ => Err(ApiError::bad_call("this envelope has no quantity")),
        }
    }

    /// `envelopeSpacing` of a plane envelope.
    ///
    /// # Errors
    /// Code 3 on another envelope kind.
    pub fn envelope_spacing(&self) -> ApiResult<&ValueInput> {
        match &self.kind {
            EnvelopeInputKind::Plane {
                envelope_spacing, ..
            } => Ok(envelope_spacing),
            _ => Err(ApiError::bad_call("this envelope has no envelopeSpacing")),
        }
    }

    /// `envelopeSpacing` (set): needs the entitlement, then a value.
    ///
    /// # Errors
    /// Code 3 on another envelope kind, without the entitlement, or for null.
    pub fn set_envelope_spacing(&mut self, value: Option<ValueInput>) -> ApiResult<()> {
        let advanced = self.advanced;
        match &mut self.kind {
            EnvelopeInputKind::Plane {
                envelope_spacing, ..
            } => {
                if !advanced {
                    return Err(ApiError::bad_call(
                        "the envelope spacing needs advanced arrange",
                    ));
                }
                *envelope_spacing = require_value(value, "envelopeSpacing")?;
                Ok(())
            }
            _ => Err(ApiError::bad_call("this envelope has no envelopeSpacing")),
        }
    }

    /// `profilesOrFaces` of a profile/face envelope.
    ///
    /// # Errors
    /// Code 3 on another envelope kind.
    pub fn profiles_or_faces(&self) -> ApiResult<&[EntityRef]> {
        match &self.kind {
            EnvelopeInputKind::ProfileOrFace { profiles_or_faces } => Ok(profiles_or_faces),
            _ => Err(ApiError::bad_call("this envelope has no profiles or faces")),
        }
    }

    /// `profilesOrFaces` (set).
    ///
    /// # Errors
    /// Code 3 on another envelope kind, or when the list holds no usable profile or planar
    /// face, an entry that is neither, or more than one entry without the entitlement.
    pub fn set_profiles_or_faces(
        &mut self,
        host: &dyn ArrangeHost,
        entities: &[EntityRef],
    ) -> ApiResult<()> {
        check_profiles_or_faces(host, entities, self.advanced)?;
        match &mut self.kind {
            EnvelopeInputKind::ProfileOrFace { profiles_or_faces } => {
                *profiles_or_faces = entities.to_vec();
                Ok(())
            }
            _ => Err(ApiError::bad_call("this envelope has no profiles or faces")),
        }
    }
}

/// The checks of a profile/face envelope list: not empty, one entry without the
/// entitlement, every entry a profile or a planar face, and every profile the only profile
/// of its sketch (refused here rather than at compute, `UNCERTAIN.md` U-ARR-5).
pub(crate) fn check_profiles_or_faces(
    host: &dyn ArrangeHost,
    entities: &[EntityRef],
    advanced: bool,
) -> ApiResult<()> {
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
    if entities
        .iter()
        .any(|e| host.is_profile(e) && host.sketch_profile_count(e) != 1)
    {
        return Err(ApiError::bad_call(
            "a profile envelope must be the only profile of its sketch",
        ));
    }
    Ok(())
}

/// The solver context a component setter is checked against.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ComponentContext {
    /// The solver.
    pub solver: ArrangeSolverType,
    /// Whether the advanced-arrange entitlement is on.
    pub advanced: bool,
    /// Whether the arrangement creates copies (false: move mode).
    pub create_copies: bool,
}

/// `ArrangeComponent`: one occurrence or face to arrange, with its 2D settings.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeComponent {
    pub(crate) part: EntityRef,
    pub(crate) occurrence: OccurrencePath,
    quantity: i32,
    is_direction_flipped: bool,
    rotation_type: ArrangeRotationType,
    rotation: f64,
    priority: ArrangePriority,
    is_filler: bool,
    zero_direction: Vector3,
    up_direction: Vector3,
}

/// The default priority of a component (`UNCERTAIN.md` U-ARR-9).
pub const DEFAULT_PRIORITY: ArrangePriority = ArrangePriority::Medium;

impl ArrangeComponent {
    /// `occurrenceOrFace`: what was passed to `add`.
    #[must_use]
    pub const fn occurrence_or_face(&self) -> &EntityRef {
        &self.part
    }

    /// `occurrence`: the occurrence, or the one containing the face.
    #[must_use]
    pub const fn occurrence(&self) -> &OccurrencePath {
        &self.occurrence
    }

    /// `quantity`: −1 uses the global quantity (2D; 3D always arranges one).
    #[must_use]
    pub const fn quantity(&self) -> i32 {
        self.quantity
    }

    /// `isDirectionFlipped` (2D).
    #[must_use]
    pub const fn is_direction_flipped(&self) -> bool {
        self.is_direction_flipped
    }

    /// `rotationType` (2D).
    #[must_use]
    pub const fn rotation_type(&self) -> ArrangeRotationType {
        self.rotation_type
    }

    /// `rotation`: radians, counter-clockwise from `zeroDirection` (2D true shape).
    #[must_use]
    pub const fn rotation(&self) -> f64 {
        self.rotation
    }

    /// `priority` (2D).
    #[must_use]
    pub const fn priority(&self) -> ArrangePriority {
        self.priority
    }

    /// `isFiller` (2D true shape).
    #[must_use]
    pub const fn is_filler(&self) -> bool {
        self.is_filler
    }

    /// `zeroDirection`: the zero-angle reference direction.
    #[must_use]
    pub const fn zero_direction(&self) -> Vector3 {
        self.zero_direction
    }

    /// `upDirection`: the up direction, reversed while the direction is flipped.
    #[must_use]
    pub fn up_direction(&self) -> Vector3 {
        if self.is_direction_flipped {
            -self.up_direction
        } else {
            self.up_direction
        }
    }

    /// The number of copies this component asks for given the global quantity; one in
    /// move mode and for the 3D solver.
    #[must_use]
    pub fn copies(&self, ctx: ComponentContext, global_quantity: i64) -> i64 {
        if ctx.solver == ArrangeSolverType::Box3D || !ctx.create_copies {
            1
        } else if self.quantity == -1 {
            global_quantity
        } else {
            i64::from(self.quantity)
        }
    }

    /// The effective rotation type (the global one when this component defers to it).
    #[must_use]
    pub fn effective_rotation(&self, global: ArrangeRotationType) -> ArrangeRotationType {
        if self.rotation_type == ArrangeRotationType::Global {
            global
        } else {
            self.rotation_type
        }
    }
}

/// A component with the solver context its setters are checked against.
#[derive(Debug)]
pub struct ArrangeComponentMut<'a> {
    pub(crate) component: &'a mut ArrangeComponent,
    pub(crate) ctx: ComponentContext,
}

impl ArrangeComponentMut<'_> {
    /// The component.
    #[must_use]
    pub fn get(&self) -> &ArrangeComponent {
        self.component
    }

    /// `quantity` (set). In order: the entitlement, move mode, then values below −1.
    ///
    /// # Errors
    /// Code 3 without the entitlement, in move mode, or below −1.
    pub fn set_quantity(&mut self, value: i32) -> ApiResult<()> {
        if !self.ctx.advanced {
            return Err(ApiError::bad_call(
                "a component quantity needs advanced arrange",
            ));
        }
        if !self.ctx.create_copies {
            return Err(ApiError::bad_call(
                "a component quantity needs copies to be created",
            ));
        }
        if value < -1 {
            return Err(ApiError::bad_call(
                "a component quantity must be -1 or more",
            ));
        }
        self.component.quantity = value;
        Ok(())
    }

    /// `isDirectionFlipped` (set).
    pub fn set_is_direction_flipped(&mut self, value: bool) {
        self.component.is_direction_flipped = value;
    }

    /// `rotationType` (set).
    pub fn set_rotation_type(&mut self, value: ArrangeRotationType) {
        self.component.rotation_type = value;
    }

    fn require_true_shape(&self, what: &str) -> ApiResult<()> {
        if self.ctx.solver == ArrangeSolverType::TrueShape2D {
            Ok(())
        } else {
            Err(ApiError::bad_call(format!(
                "{what} is only used by the true-shape solver"
            )))
        }
    }

    /// `rotation` (set).
    ///
    /// # Errors
    /// Code 3 for the rectangular and 3D solvers.
    pub fn set_rotation(&mut self, value: f64) -> ApiResult<()> {
        self.require_true_shape("a rotation")?;
        self.component.rotation = value;
        Ok(())
    }

    /// `setRotationUsingEdge`: sets `rotation` so the edge direction, projected into the
    /// nesting plane, becomes the zero angle; it is the counter-clockwise angle about the up
    /// direction from `zeroDirection` to the edge (`UNCERTAIN.md` U-ARR-8 for curved edges:
    /// the chord direction is used).
    ///
    /// # Errors
    /// Code 3 for the rectangular and 3D solvers, a null or non-edge argument, an edge
    /// that does not resolve or lies along the up direction, or a component whose occurrence
    /// no longer resolves.
    pub fn set_rotation_using_edge(
        &mut self,
        host: &dyn ArrangeHost,
        edge: Option<&EntityRef>,
    ) -> ApiResult<()> {
        self.require_true_shape("a rotation")?;
        let edge = edge.ok_or_else(|| ApiError::bad_call("the edge needs a value"))?;
        if !host.is_edge(edge) {
            return Err(ApiError::bad_call("the entity is not a B-Rep edge"));
        }
        if !host.resolves(&self.component.occurrence) {
            return Err(ApiError::bad_call(
                "the component's occurrence does not resolve",
            ));
        }
        let dir = host
            .edge_direction(edge)
            .ok_or_else(|| ApiError::bad_call("the edge does not resolve"))?;
        let up = self.component.up_direction;
        let zero = self.component.zero_direction;
        let side = up.cross(zero);
        let (x, y) = (dir.dot(zero), dir.dot(side));
        if x == 0.0 && y == 0.0 {
            return Err(ApiError::bad_call(
                "the edge is perpendicular to the nesting plane",
            ));
        }
        self.component.rotation = y.atan2(x);
        Ok(())
    }

    /// `priority` (set).
    ///
    /// # Errors
    /// Code 3 for the 3D solver.
    pub fn set_priority(&mut self, value: ArrangePriority) -> ApiResult<()> {
        if self.ctx.solver == ArrangeSolverType::Box3D {
            return Err(ApiError::bad_call("the 3D solver has no priorities"));
        }
        self.component.priority = value;
        Ok(())
    }

    /// `isFiller` (set). In order: move mode, then the solver.
    ///
    /// # Errors
    /// Code 3 in move mode or for the rectangular and 3D solvers.
    pub fn set_is_filler(&mut self, value: bool) -> ApiResult<()> {
        if !self.ctx.create_copies {
            return Err(ApiError::bad_call("filler parts need copies to be created"));
        }
        self.require_true_shape("a filler")?;
        self.component.is_filler = value;
        Ok(())
    }
}

/// `ArrangeComponents`: the components of an input or of an existing feature.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ArrangeComponents {
    items: Vec<ArrangeComponent>,
}

impl ArrangeComponents {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> ApiResult<&ArrangeComponent> {
        self.items
            .get(index)
            .ok_or_else(|| ApiError::bad_call("component index out of range"))
    }

    /// Every component in order.
    #[must_use]
    pub fn as_slice(&self) -> &[ArrangeComponent] {
        &self.items
    }

    pub(crate) fn item_mut(
        &mut self,
        index: usize,
        ctx: ComponentContext,
    ) -> ApiResult<ArrangeComponentMut<'_>> {
        let component = self
            .items
            .get_mut(index)
            .ok_or_else(|| ApiError::bad_call("component index out of range"))?;
        Ok(ArrangeComponentMut { component, ctx })
    }

    /// `add(occurrenceOrFace)`. 2D: an occurrence lies on its largest planar face, a planar
    /// face orients its part (face up when `face_up`). 3D: a face only names its occurrence
    /// and the original orientation is kept. The same occurrence twice is refused
    /// (`UNCERTAIN.md` U-ARR-7); so is a face that is not planar for 2D (U-ARR-6).
    ///
    /// # Errors
    /// Code 3 for anything other than an occurrence or face, a face that is not planar
    /// (2D), an occurrence that does not resolve or is already in the arrangement, or a
    /// part with no planar face to lie on.
    pub fn add(
        &mut self,
        host: &dyn ArrangeHost,
        solver: ArrangeSolverType,
        face_up: bool,
        part: &EntityRef,
    ) -> ApiResult<usize> {
        let is_face = matches!(part, EntityRef::Face(_));
        if !(matches!(part, EntityRef::Occurrence(_)) || is_face) {
            return Err(ApiError::bad_call(
                "only an occurrence or a face can be arranged",
            ));
        }
        if is_face && !host.is_face(part) {
            return Err(ApiError::bad_call("the face does not resolve"));
        }
        if is_face && is_2d(solver) && !host.is_planar_face(part) {
            return Err(ApiError::bad_call("a 2D arrangement needs a planar face"));
        }
        let occurrence = host
            .owning_occurrence(part)
            .filter(|p| host.resolves(p))
            .ok_or_else(|| ApiError::bad_call("the occurrence does not resolve"))?;
        if self.items.iter().any(|c| c.occurrence == occurrence) {
            return Err(ApiError::bad_call("the occurrence is already arranged"));
        }
        let (up, zero) = if is_2d(solver) {
            host.part_orientation(part, face_up)
                .ok_or_else(|| ApiError::bad_call("the part has no planar face to lie on"))?
        } else {
            (Vector3::new(0.0, 0.0, 1.0), Vector3::new(1.0, 0.0, 0.0))
        };
        self.items.push(ArrangeComponent {
            part: part.clone(),
            occurrence,
            quantity: -1,
            is_direction_flipped: false,
            rotation_type: ArrangeRotationType::Global,
            rotation: 0.0,
            priority: DEFAULT_PRIORITY,
            is_filler: false,
            zero_direction: zero,
            up_direction: up,
        });
        Ok(self.items.len() - 1)
    }

    /// `ArrangeComponent.deleteMe()`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn delete(&mut self, index: usize) -> ApiResult<()> {
        if index >= self.items.len() {
            return Err(ApiError::bad_call("component index out of range"));
        }
        self.items.remove(index);
        Ok(())
    }
}

/// `ArrangeFeatureInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeFeatureInput {
    solver: ArrangeSolverType,
    advanced: bool,
    definition: ArrangeDefinitionInput,
    components: ArrangeComponents,
    envelope: Option<ArrangeEnvelopeInput>,
    next_handle: u64,
}

impl ArrangeFeatureInput {
    /// `ArrangeFeatures.createInput(solverType)`; `advanced` is the local advanced-arrange
    /// switch.
    #[must_use]
    pub fn new(solver: ArrangeSolverType, advanced: bool) -> Self {
        Self {
            solver,
            advanced,
            definition: ArrangeDefinitionInput::new(solver, advanced),
            components: ArrangeComponents::default(),
            envelope: None,
            next_handle: 1,
        }
    }

    /// `solverType`.
    #[must_use]
    pub const fn solver_type(&self) -> ArrangeSolverType {
        self.solver
    }

    /// Whether the advanced-arrange entitlement is on for this input.
    #[must_use]
    pub const fn is_advanced(&self) -> bool {
        self.advanced
    }

    /// `definition`.
    #[must_use]
    pub const fn definition(&self) -> &ArrangeDefinitionInput {
        &self.definition
    }

    /// `definition` for editing.
    pub fn definition_mut(&mut self) -> &mut ArrangeDefinitionInput {
        &mut self.definition
    }

    /// `isCreateCopies` (set): only before creation, which is always the case on an input.
    pub fn set_is_create_copies(&mut self, value: bool) {
        self.definition.is_create_copies = value;
    }

    /// `arrangeComponents`.
    #[must_use]
    pub const fn arrange_components(&self) -> &ArrangeComponents {
        &self.components
    }

    /// The context component setters are checked against.
    #[must_use]
    pub const fn component_context(&self) -> ComponentContext {
        ComponentContext {
            solver: self.solver,
            advanced: self.advanced,
            create_copies: self.definition.is_create_copies,
        }
    }

    /// `arrangeComponents.add(occurrenceOrFace)`; returns the new component's index.
    ///
    /// # Errors
    /// As [`ArrangeComponents::add`].
    pub fn add_component(&mut self, host: &dyn ArrangeHost, part: &EntityRef) -> ApiResult<usize> {
        self.components.add(
            host,
            self.solver,
            self.definition.is_global_direction_face_up,
            part,
        )
    }

    /// A component for editing, checked against this input's context.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn component_mut(&mut self, index: usize) -> ApiResult<ArrangeComponentMut<'_>> {
        let ctx = self.component_context();
        self.components.item_mut(index, ctx)
    }

    /// `ArrangeComponent.deleteMe()` on an input.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn delete_component(&mut self, index: usize) -> ApiResult<()> {
        self.components.delete(index)
    }

    fn replace_envelope(&mut self, kind: EnvelopeInputKind) -> EnvelopeHandle {
        let handle = EnvelopeHandle(self.next_handle);
        self.next_handle += 1;
        self.envelope = Some(ArrangeEnvelopeInput::new(handle, self.advanced, kind));
        handle
    }

    fn check_plane(&self, host: &dyn ArrangeHost, plane: &EntityRef) -> ApiResult<()> {
        if host.is_construction_plane(plane) {
            Ok(())
        } else {
            Err(ApiError::bad_call(
                "the plane is not a valid construction plane",
            ))
        }
    }

    /// `setPlaneEnvelope(plane, length, width)`: replaces any earlier envelope input. A
    /// failed call keeps the earlier one valid (`UNCERTAIN.md` U-ARR-18). A 3D input refuses
    /// a 2D envelope here (`UNCERTAIN.md` U-ARR-1).
    ///
    /// # Errors
    /// Code 3 on a 3D input or for an invalid plane.
    pub fn set_plane_envelope(
        &mut self,
        host: &dyn ArrangeHost,
        plane: &EntityRef,
        length: ValueInput,
        width: ValueInput,
    ) -> ApiResult<EnvelopeHandle> {
        if !is_2d(self.solver) {
            return Err(ApiError::bad_call("a 3D arrangement needs a 3D envelope"));
        }
        self.check_plane(host, plane)?;
        Ok(self.replace_envelope(EnvelopeInputKind::Plane {
            plane: plane.clone(),
            length,
            width,
            origin_x_offset: ValueInput::Real(0.0),
            origin_y_offset: ValueInput::Real(0.0),
            quantity: ValueInput::Real(-1.0),
            envelope_spacing: ValueInput::Real(DEFAULT_ENVELOPE_SPACING),
        }))
    }

    /// `setProfileOrFaceEnvelope(profilesOrFaces)`: one envelope per entry.
    ///
    /// # Errors
    /// Code 3 on a 3D input, for more than one entry without the entitlement, or for an
    /// empty list or an entry that is neither a profile nor a planar face.
    pub fn set_profile_or_face_envelope(
        &mut self,
        host: &dyn ArrangeHost,
        profiles_or_faces: &[EntityRef],
    ) -> ApiResult<EnvelopeHandle> {
        if !is_2d(self.solver) {
            return Err(ApiError::bad_call("a 3D arrangement needs a 3D envelope"));
        }
        check_profiles_or_faces(host, profiles_or_faces, self.advanced)?;
        Ok(self.replace_envelope(EnvelopeInputKind::ProfileOrFace {
            profiles_or_faces: profiles_or_faces.to_vec(),
        }))
    }

    /// `set3DEnvelope(plane, length, width, height)`.
    ///
    /// # Errors
    /// Code 3 on a 2D input or for an invalid plane.
    pub fn set_3d_envelope(
        &mut self,
        host: &dyn ArrangeHost,
        plane: &EntityRef,
        length: ValueInput,
        width: ValueInput,
        height: ValueInput,
    ) -> ApiResult<EnvelopeHandle> {
        if is_2d(self.solver) {
            return Err(ApiError::bad_call("a 2D arrangement needs a 2D envelope"));
        }
        self.check_plane(host, plane)?;
        Ok(self.replace_envelope(EnvelopeInputKind::Box3D {
            plane: plane.clone(),
            length,
            width,
            height,
            origin_x_offset: ValueInput::Real(0.0),
            origin_y_offset: ValueInput::Real(0.0),
            ceiling_clearance: ValueInput::Real(0.0),
        }))
    }

    /// `isValid` of an envelope input object.
    #[must_use]
    pub fn is_envelope_valid(&self, handle: EnvelopeHandle) -> bool {
        self.envelope.as_ref().is_some_and(|e| e.handle == handle)
    }

    /// The current envelope input, if any.
    #[must_use]
    pub const fn current_envelope(&self) -> Option<&ArrangeEnvelopeInput> {
        self.envelope.as_ref()
    }

    /// An envelope input object.
    ///
    /// # Errors
    /// Code 4 when a later `set*Envelope` call replaced it.
    pub fn envelope(&self, handle: EnvelopeHandle) -> ApiResult<&ArrangeEnvelopeInput> {
        self.envelope
            .as_ref()
            .filter(|e| e.handle == handle)
            .ok_or_else(|| ApiError::deleted("the envelope input was replaced"))
    }

    /// An envelope input object for editing.
    ///
    /// # Errors
    /// Code 4 when a later `set*Envelope` call replaced it.
    pub fn envelope_mut(&mut self, handle: EnvelopeHandle) -> ApiResult<&mut ArrangeEnvelopeInput> {
        self.envelope
            .as_mut()
            .filter(|e| e.handle == handle)
            .ok_or_else(|| ApiError::deleted("the envelope input was replaced"))
    }
}
