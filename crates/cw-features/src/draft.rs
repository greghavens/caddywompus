//! Draft (§11, `DraftFeatures.h`, `DraftFeature.h`, `DraftFeatureInput.h`).
//!
//! The draft pulls a set of faces away from a plane (or a parting line), with
//! one angle per side. The settled surface modelled here:
//!
//! - §11.1 `DraftFeatures.createInput(inputFaces, plane, isTangentChain = true)`:
//!   a null face list fails with code 3, then a null plane (code 3); the pick
//!   point is always the `pointOnFace` of the **first** face. The accepted plane
//!   types are BRepFace and ConstructionPlane. Planarity is not checked: the
//!   pull direction is the face normal, and a non-planar pull face leaves the
//!   body unchanged.
//! - §11.2 input defaults: tangent chain on, flip off, draft type Fixed plane,
//!   fixed-plane angle mode Relative, moving-parting-line direction Both angles,
//!   no angle set; the internal draft kind 1 (fixed plane), internal angle mode 1
//!   (Relative) and internal moving direction 3 (Both angles) report the enums
//!   above (the input constructor).
//! - Angle storage (§11.2, the angle setters):
//!   `setSingleAngle` stores the angle as angle one and the
//!   flag; with `isSymmetric` it also stores the same angle as angle two and
//!   clears the two-angles flag; without it a previously stored angle two is
//!   **not** cleared. `setTwoAngles` stores both and sets the two-angles flag;
//!   it does not change `isSymmetric` (U-DR1: the getter reports the value last
//!   passed to `setSingleAngle`, false by default).
//! - At `add` (§11.2): the request direction type is "two sides" (2) when the
//!   two-angles flag is set, otherwise "symmetric" (3) when `isSymmetric` is
//!   true, otherwise "one side" (1). Both request angles (parameter names
//!   `alongAngle` and `againstAngle`) start at **0.0**; for a moving parting
//!   line the along angle comes from the moving-parting-line angle and the
//!   against angle copies it; otherwise the along angle comes from angle one
//!   when stored, the against angle from angle two when both are stored, and
//!   when `isSymmetric` is true the against angle is overwritten with the along
//!   angle. `add` **without any angle** does not fail: the angles are 0, and a
//!   zero taper leaves the body unchanged and the feature healthy. An along or
//!   against angle outside `[-π/2, π/2]` fails `add` with code 2.
//! - §11.3 feature surface: `inputFaces`/`plane`/`isTangentChain`/
//!   `isDirectionFlipped` get/set ([RB] marks on the sets), `draftDefinition ->
//!   ExtentDefinition` (AngleExtentDefinition for a single angle,
//!   TwoSidesAngleExtentDefinition for two sides; **null for non-parametric**),
//!   the parting-line properties (get only; they change through the three
//!   `set*DraftFeatureType` methods), `fixedPlaneAngleMode` (get/set). The
//!   `inputFaces`, `partingLineCurves` and `movingPartingLineFixedEdges`
//!   getters are gated (§1.6): code 3 when the marker is not immediately
//!   before the feature. Every feature setter and type switch fails in a
//!   **direct** design; the settled order (§24.7 DraftFeature row) is a null argument
//!   first, then the direct-design rejection, then the roll-back gate (§1.6).
//! - §24.6 roles: `Angle1`, `Angle2`, in that order, for every draft (an
//!   unset angle has the value 0).
//! - `setSingleAngle`/`setTwoAngles` return true on success.

use cw_topology::{EdgeId, FaceId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{ExtentDefinition, ExtentKindData, PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::SketchCurveId;

/// The draft feature types (§ enum table): `FixedPlaneDraftFeatureType=0`,
/// `PartingLineDraftFeatureType=1`. The default is **Fixed plane** (the input
/// constructor's internal draft kind 1, §11.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum DraftFeatureTypes {
    /// FixedPlaneDraftFeatureType (0) — the default.
    #[default]
    FixedPlaneDraftFeatureType = 0,
    /// PartingLineDraftFeatureType (1).
    PartingLineDraftFeatureType = 1,
}

impl DraftFeatureTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The fixed-plane angle modes (§ enum table): `FixedPlaneRelativeAngleMode=0`,
/// `FixedPlaneAbsoluteAngleMode=1`. The default is **Relative** (the input
/// constructor's internal angle mode 1, §11.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum FixedPlaneAngleModes {
    /// FixedPlaneRelativeAngleMode (0) — the default.
    #[default]
    FixedPlaneRelativeAngleMode = 0,
    /// FixedPlaneAbsoluteAngleMode (1).
    FixedPlaneAbsoluteAngleMode = 1,
}

impl FixedPlaneAngleModes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The moving-parting-line directions (§ enum table):
/// `AngleAboveMovingPartingLineDirection=0`,
/// `AngleBelowMovingPartingLineDirection=1`,
/// `BothAnglesMovingPartingLineDirection=2`. The default is **Both angles**
/// (the input constructor's internal moving direction 3, §11.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum MovingPartingLineDirections {
    /// AngleAboveMovingPartingLineDirection (0).
    AngleAboveMovingPartingLineDirection = 0,
    /// AngleBelowMovingPartingLineDirection (1).
    AngleBelowMovingPartingLineDirection = 1,
    /// BothAnglesMovingPartingLineDirection (2) — the default.
    #[default]
    BothAnglesMovingPartingLineDirection = 2,
}

impl MovingPartingLineDirections {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The parting-line types (§ enum table): `FixedPartingLineType=0`,
/// `MovingPartingLineType=1`. The default is **Fixed** (§11.3). The property
/// carries no meaning unless the draft type is PartingLine (§11.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum PartingLineTypes {
    /// FixedPartingLineType (0) — the default.
    #[default]
    FixedPartingLineType = 0,
    /// MovingPartingLineType (1).
    MovingPartingLineType = 1,
}

impl PartingLineTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The draft request's direction type, settled at `add` (§11.2): "one side"
/// (1), "two sides" (2) or "symmetric" (3). This is the request's internal
/// value, not an API enum; the feature view reports it through
/// [`DraftFeature::request_sides`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DraftRequestSides {
    /// One side (1): one angle on one side of the plane.
    OneSide = 1,
    /// Two sides (2): the two-angles flag is set.
    TwoSides = 2,
    /// Symmetric (3): `isSymmetric` is true (and the two-angles flag is not).
    Symmetric = 3,
}

impl DraftRequestSides {
    /// The numeric value the request carries (§11.2).
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The plane that gives the pull direction (§11.1): a BRepFace (planar only —
/// planarity is a kernel property this layer cannot read) or a ConstructionPlane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DraftPlane {
    /// A BRepFace used as the pull plane.
    BRepFace(FaceId),
    /// A ConstructionPlane used as the pull plane.
    ConstructionPlane(PlaneId),
}

/// A parting-line curve (§11.2): a sketch curve and/or a BRepEdge. A curve of
/// another kind fails the type switch with code 3 (§24.7).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DraftPartingCurve {
    /// A sketch curve.
    SketchCurve(SketchCurveId),
    /// A BRep edge.
    BRepEdge(EdgeId),
}

// ---------------------------------------------------------------------------
// The input (§11.2)
// ---------------------------------------------------------------------------

/// The `DraftFeatureInput` (§11.2): the factory is
/// [`DraftFeatures::create_input`]; [`add_draft`] commits it.
///
/// Defaults (§11.2, the input constructor): tangent chain on, flip off,
/// draft type Fixed plane, fixed-plane angle mode Relative, moving-parting-line
/// direction Both angles, parting-line type Fixed, no angle set, `isSymmetric`
/// false (U-DR1), the internal two-angles flag false.
#[derive(Clone, Debug)]
pub struct DraftFeatureInput {
    /// The faces the draft pulls (§11.1); the pick point is the `pointOnFace`
    /// of the first face.
    pub(crate) input_faces: Vec<FaceId>,
    /// The pull plane (§11.1).
    pub(crate) plane: Option<DraftPlane>,
    /// `isTangentChain`: include faces tangent to the inputs (default true).
    pub(crate) is_tangent_chain: bool,
    /// `isDirectionFlipped` (default false).
    pub(crate) is_direction_flipped: bool,
    /// `draftType` (default Fixed plane).
    pub(crate) draft_type: DraftFeatureTypes,
    /// `partingLineType` (default Fixed, §11.3).
    pub(crate) parting_line_type: PartingLineTypes,
    /// `movingPartingLineDirection` (default Both angles).
    pub(crate) moving_parting_line_direction: MovingPartingLineDirections,
    /// `fixedPlaneAngleMode` (default Relative).
    pub(crate) fixed_plane_angle_mode: FixedPlaneAngleModes,
    /// The parting-line curves (§11.2).
    pub(crate) parting_line_curves: Vec<DraftPartingCurve>,
    /// The chaining flag of the last type switch (§11.2).
    pub(crate) parting_line_is_chained: bool,
    /// The fixed edges of the moving parting line (§11.2); may be empty.
    pub(crate) moving_parting_line_fixed_edges: Vec<EdgeId>,
    /// The moving-parting-line angle (§11.2): it **replaces** any angle set by
    /// `setSingleAngle`/`setTwoAngles` at `add`.
    pub(crate) moving_parting_line_angle: Option<ValueInput>,
    /// Angle one: the single angle or side one (§11.2).
    pub(crate) angle_one: Option<ValueInput>,
    /// Angle two: null for a single angle (§11.2).
    pub(crate) angle_two: Option<ValueInput>,
    /// `isSymmetric`: the flag last passed to `setSingleAngle` (false by
    /// default, U-DR1).
    pub(crate) is_symmetric: bool,
    /// The internal "two angles" flag set by `setTwoAngles` (§11.2).
    pub(crate) two_angles: bool,
    /// The target base feature (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl Default for DraftFeatureInput {
    fn default() -> Self {
        Self {
            input_faces: Vec::new(),
            plane: None,
            is_tangent_chain: true,
            is_direction_flipped: false,
            draft_type: DraftFeatureTypes::default(),
            parting_line_type: PartingLineTypes::default(),
            moving_parting_line_direction: MovingPartingLineDirections::default(),
            fixed_plane_angle_mode: FixedPlaneAngleModes::default(),
            parting_line_curves: Vec::new(),
            parting_line_is_chained: false,
            moving_parting_line_fixed_edges: Vec::new(),
            moving_parting_line_angle: None,
            angle_one: None,
            angle_two: None,
            is_symmetric: false,
            two_angles: false,
            target_base_feature: None,
        }
    }
}

impl DraftFeatureInput {
    /// A fresh input with the §11.2 constructor defaults.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `inputFaces` (get/set [RB], §11.2). The typed setter stores the list;
    /// the null check lives on the raw path (§24.7).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `inputFaces` (set [RB], §11.2): a null list fails with code 3 (§24.7).
    pub fn set_input_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        self.input_faces = faces;
        Ok(())
    }

    /// `plane` (get/set [RB], §11.2).
    #[must_use]
    pub const fn plane(&self) -> Option<DraftPlane> {
        self.plane
    }

    /// `plane` (set [RB], §11.2): a null plane fails with code 3 (§24.7).
    pub fn set_plane(&mut self, plane: Option<DraftPlane>) -> Result<(), FeatureError> {
        let Some(plane) = plane else {
            return Err(FeatureError::NullArgument("plane"));
        };
        self.plane = Some(plane);
        Ok(())
    }

    /// `isTangentChain` (get/set [RB], §11.2): default true.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set [RB], §11.2).
    pub const fn set_is_tangent_chain(&mut self, is_tangent_chain: bool) {
        self.is_tangent_chain = is_tangent_chain;
    }

    /// `isDirectionFlipped` (get/set [RB], §11.2): default false.
    #[must_use]
    pub const fn is_direction_flipped(&self) -> bool {
        self.is_direction_flipped
    }

    /// `isDirectionFlipped` (set [RB], §11.2).
    pub const fn set_is_direction_flipped(&mut self, is_direction_flipped: bool) {
        self.is_direction_flipped = is_direction_flipped;
    }

    /// `draftType` (get, PREVIEW §11.2): Fixed plane by default.
    #[must_use]
    pub const fn draft_type(&self) -> DraftFeatureTypes {
        self.draft_type
    }

    /// `partingLineType` (get, PREVIEW §11.2): Fixed by default.
    #[must_use]
    pub const fn parting_line_type(&self) -> PartingLineTypes {
        self.parting_line_type
    }

    /// `movingPartingLineDirection` (get, PREVIEW §11.2): Both angles by
    /// default.
    #[must_use]
    pub const fn moving_parting_line_direction(&self) -> MovingPartingLineDirections {
        self.moving_parting_line_direction
    }

    /// `partingLineCurves` (get, PREVIEW §11.2).
    #[must_use]
    pub fn parting_line_curves(&self) -> &[DraftPartingCurve] {
        &self.parting_line_curves
    }

    /// `movingPartingLineFixedEdges` (get, PREVIEW §11.2).
    #[must_use]
    pub fn moving_parting_line_fixed_edges(&self) -> &[EdgeId] {
        &self.moving_parting_line_fixed_edges
    }

    /// `angleOne` (get, §11.2): the single angle or side one.
    #[must_use]
    pub const fn angle_one(&self) -> Option<&ValueInput> {
        self.angle_one.as_ref()
    }

    /// `angleTwo` (get, §11.2): null for a single angle.
    #[must_use]
    pub const fn angle_two(&self) -> Option<&ValueInput> {
        self.angle_two.as_ref()
    }

    /// `isSymmetric` (get, §11.2, U-DR1): the flag last passed to
    /// `setSingleAngle`, false by default.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `setSingleAngle(isSymmetric, angle)` (§11.2): one angle for all faces.
    /// A null angle fails with code 3. Stores the angle as angle one and the
    /// flag; with `isSymmetric` it also stores the same angle as angle two and
    /// clears the two-angles flag; without it a previously stored angle two is
    /// **not** cleared.
    ///
    /// # Errors
    /// Code 3 for a null angle (§24.7).
    pub fn set_single_angle(
        &mut self,
        is_symmetric: bool,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(angle) = angle else {
            return Err(FeatureError::NullArgument("angle"));
        };
        self.angle_one = Some(angle.clone());
        self.is_symmetric = is_symmetric;
        if is_symmetric {
            self.angle_two = Some(angle);
        }
        self.two_angles = false;
        Ok(true)
    }

    /// `setTwoAngles(angleOne, angleTwo)` (§11.2): split at the plane or
    /// parting line, with an independent angle per side. A null in either fails
    /// with code 3 (angle one checked first, §24.7). Stores both and sets the
    /// two-angles flag; it does **not** change `isSymmetric` (U-DR1).
    ///
    /// # Errors
    /// Code 3 for a null angle one, then for a null angle two (§24.7).
    pub fn set_two_angles(
        &mut self,
        angle_one: Option<ValueInput>,
        angle_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(angle_one) = angle_one else {
            return Err(FeatureError::NullArgument("angleOne"));
        };
        let Some(angle_two) = angle_two else {
            return Err(FeatureError::NullArgument("angleTwo"));
        };
        self.angle_one = Some(angle_one);
        self.angle_two = Some(angle_two);
        self.two_angles = true;
        Ok(true)
    }

    /// `setFixedPartingLineDraftFeatureType(partingLineCurves, isChained)`
    /// (§11.2 PREVIEW): the parting line stays fixed and the faces draft in or
    /// out from it. A null curve list fails with code 3, an empty list too, and
    /// a curve of the wrong kind too (§24.7; the wrong-kind case is structural
    /// in the typed form).
    ///
    /// # Errors
    /// Code 3 for a null or empty curve list (§24.7).
    pub fn set_fixed_parting_line_draft_feature_type(
        &mut self,
        parting_line_curves: Option<Vec<DraftPartingCurve>>,
        is_chained: bool,
    ) -> Result<bool, FeatureError> {
        let Some(curves) = parting_line_curves else {
            return Err(FeatureError::NullArgument("partingLineCurves"));
        };
        if curves.is_empty() {
            return Err(FeatureError::InvalidArgument(
                "the fixed parting line has no curves",
            ));
        }
        self.draft_type = DraftFeatureTypes::PartingLineDraftFeatureType;
        self.parting_line_type = PartingLineTypes::FixedPartingLineType;
        self.parting_line_curves = curves;
        self.parting_line_is_chained = is_chained;
        Ok(true)
    }

    /// `setMovingPartingLineDraftFeatureType(partingLineCurves, isChained,
    /// direction, angle, fixedEdges)` (§11.2 PREVIEW): the parting line moves to
    /// achieve the angle. **The angle replaces any angle set by
    /// `setSingleAngle`/`setTwoAngles`** at `add`. A null angle fails with code
    /// 3 (§24.7). `fixedEdges` may be empty.
    ///
    /// # Errors
    /// Code 3 for a null angle (§24.7).
    pub fn set_moving_parting_line_draft_feature_type(
        &mut self,
        parting_line_curves: Vec<DraftPartingCurve>,
        is_chained: bool,
        direction: MovingPartingLineDirections,
        angle: Option<ValueInput>,
        fixed_edges: Vec<EdgeId>,
    ) -> Result<bool, FeatureError> {
        let Some(angle) = angle else {
            return Err(FeatureError::NullArgument("angle"));
        };
        self.draft_type = DraftFeatureTypes::PartingLineDraftFeatureType;
        self.parting_line_type = PartingLineTypes::MovingPartingLineType;
        self.moving_parting_line_direction = direction;
        self.moving_parting_line_angle = Some(angle);
        self.parting_line_curves = parting_line_curves;
        self.parting_line_is_chained = is_chained;
        self.moving_parting_line_fixed_edges = fixed_edges;
        Ok(true)
    }

    /// `setFixedPlaneDraftFeatureType()` (§11.2 PREVIEW): the pull plane
    /// intersects the model and sets the draft start.
    #[must_use]
    pub fn set_fixed_plane_draft_feature_type(&mut self) -> bool {
        self.draft_type = DraftFeatureTypes::FixedPlaneDraftFeatureType;
        true
    }

    /// `fixedPlaneAngleMode` (get/set, §11.2 PREVIEW): Relative by default.
    /// Relative: the given angle is added on top of the angle the face already
    /// has. Absolute: the result angle is measured from the pull plane.
    #[must_use]
    pub const fn fixed_plane_angle_mode(&self) -> FixedPlaneAngleModes {
        self.fixed_plane_angle_mode
    }

    /// `fixedPlaneAngleMode` (set, §11.2 PREVIEW).
    pub const fn set_fixed_plane_angle_mode(&mut self, mode: FixedPlaneAngleModes) {
        self.fixed_plane_angle_mode = mode;
    }

    /// `targetBaseFeature` (§3 base-class member).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §3 base-class member).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

// ---------------------------------------------------------------------------
// The state (§11.3)
// ---------------------------------------------------------------------------

/// The stored state of a parametric draft feature (§11.3). Direct features have
/// no state (§6.3 state pattern): their readbacks return null.
#[derive(Clone, Debug)]
pub struct DraftState {
    input_faces: Vec<FaceId>,
    plane: Option<DraftPlane>,
    is_tangent_chain: bool,
    is_direction_flipped: bool,
    draft_type: DraftFeatureTypes,
    parting_line_type: PartingLineTypes,
    moving_parting_line_direction: MovingPartingLineDirections,
    fixed_plane_angle_mode: FixedPlaneAngleModes,
    parting_line_curves: Vec<DraftPartingCurve>,
    parting_line_is_chained: bool,
    moving_parting_line_fixed_edges: Vec<EdgeId>,
    moving_parting_line_angle: Option<ValueInput>,
    angle_one: Option<ValueInput>,
    angle_two: Option<ValueInput>,
    is_symmetric: bool,
    two_angles: bool,
    /// The request direction type settled at `add` (§11.2).
    request_sides: DraftRequestSides,
    /// The request's along angle (§11.2): `None` reads 0.0.
    request_along_angle: Option<ValueInput>,
    /// The request's against angle (§11.2): `None` reads 0.0.
    request_against_angle: Option<ValueInput>,
    /// The §24.6 role parameters (`Angle1`, `Angle2`), in source order.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl DraftState {
    fn new(input: &DraftFeatureInput) -> Self {
        Self {
            input_faces: input.input_faces.clone(),
            plane: input.plane,
            is_tangent_chain: input.is_tangent_chain,
            is_direction_flipped: input.is_direction_flipped,
            draft_type: input.draft_type,
            parting_line_type: input.parting_line_type,
            moving_parting_line_direction: input.moving_parting_line_direction,
            fixed_plane_angle_mode: input.fixed_plane_angle_mode,
            parting_line_curves: input.parting_line_curves.clone(),
            parting_line_is_chained: input.parting_line_is_chained,
            moving_parting_line_fixed_edges: input.moving_parting_line_fixed_edges.clone(),
            moving_parting_line_angle: input.moving_parting_line_angle.clone(),
            angle_one: input.angle_one.clone(),
            angle_two: input.angle_two.clone(),
            is_symmetric: input.is_symmetric,
            two_angles: input.two_angles,
            request_sides: DraftRequestSides::OneSide,
            request_along_angle: None,
            request_against_angle: None,
            param_ids: Vec::new(),
        }
    }

    /// Sets the §24.6 role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The request direction type settled at `add` (§11.2).
    #[must_use]
    pub const fn request_sides(&self) -> DraftRequestSides {
        self.request_sides
    }

    /// The request's along angle (§11.2): `None` reads 0.0.
    #[must_use]
    pub const fn request_along_angle(&self) -> Option<&ValueInput> {
        self.request_along_angle.as_ref()
    }

    /// The request's against angle (§11.2): `None` reads 0.0.
    #[must_use]
    pub const fn request_against_angle(&self) -> Option<&ValueInput> {
        self.request_against_angle.as_ref()
    }

    /// The input faces (§11.3, gated getter).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// The stored state of the feature (§11.3), when it has one.
    fn apply_request(&mut self, along: Option<ValueInput>, against: Option<ValueInput>) {
        self.request_along_angle = along;
        self.request_against_angle = against;
    }
}

// ---------------------------------------------------------------------------
// The collection (§11.1)
// ---------------------------------------------------------------------------

/// The `DraftFeatures` collection view (§11.1): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct DraftFeatures<'a> {
    comp: &'a Component,
}

impl<'a> DraftFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Draft features in creation order (§11.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Draft)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§11.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<DraftFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(DraftFeature::new(self.comp, id))
    }

    /// `count` (§11.1): the live Draft features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§11.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<DraftFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(DraftFeature::new(self.comp, id))
    }

    /// §11.1 `createInput(inputFaces, plane, isTangentChain = true)`: the null
    /// face list check runs first, then the null plane check (code 3 each),
    /// then the faces, the plane and the tangent flag are stored through the
    /// input setters.
    #[must_use]
    pub fn create_input(
        input_faces: Vec<FaceId>,
        plane: DraftPlane,
        is_tangent_chain: bool,
    ) -> DraftFeatureInput {
        let mut input = DraftFeatureInput::new();
        input.input_faces = input_faces;
        input.plane = Some(plane);
        input.is_tangent_chain = is_tangent_chain;
        input
    }

    /// §11.1 `createInput` from the raw API: a null face list fails with code 3
    /// first, then a null plane (code 3) (§24.7 DraftFeatures row).
    pub fn create_input_raw(
        input_faces: Option<Vec<FaceId>>,
        plane: Option<DraftPlane>,
        is_tangent_chain: bool,
    ) -> Result<DraftFeatureInput, FeatureError> {
        // The null checks run in the settled order: faces first, then plane.
        let Some(input_faces) = input_faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        let Some(plane) = plane else {
            return Err(FeatureError::NullArgument("plane"));
        };
        Ok(DraftFeatures::create_input(
            input_faces,
            plane,
            is_tangent_chain,
        ))
    }

    /// §11.1 `add(input)`: creates the draft. See [`add_draft`].
    pub fn add(
        comp: &mut Component,
        input: &mut DraftFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_draft(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§11.2)
// ---------------------------------------------------------------------------

/// §11.2 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a null member at request time (the §24.7 DraftFeatureInput row).
pub fn add_draft(
    comp: &mut Component,
    input: &DraftFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_draft(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The §24.6 role order of the draft creation: `Angle1`, `Angle2`, allocated
/// for every draft.
const DRAFT_ROLES: &[&str] = &["Angle1", "Angle2"];

/// The creation checks and the feature creation (§11.2): the request direction
/// type and the two request angles are settled here (the §11.2 rules), the
/// feature is created with the §24.6 roles, and the state is stored on
/// parametric designs only.
fn create_draft(
    comp: &mut Component,
    input: &DraftFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The request direction type (§11.2): two sides when the two-angles flag is
    // set, otherwise symmetric when isSymmetric is true, otherwise one side.
    let request_sides = if input.two_angles {
        DraftRequestSides::TwoSides
    } else if input.is_symmetric {
        DraftRequestSides::Symmetric
    } else {
        DraftRequestSides::OneSide
    };

    // The request angles (§11.2): both start at 0.0 (modelled as `None`). For a
    // moving parting line the along angle comes from the moving-parting-line
    // angle and the against angle copies it; otherwise the along angle comes
    // from angle one when stored, the against angle from angle two when both
    // are stored, and when isSymmetric is true the against angle is overwritten
    // with the along angle.
    let (along, against) = if input.draft_type == DraftFeatureTypes::PartingLineDraftFeatureType
        && input.parting_line_type == PartingLineTypes::MovingPartingLineType
    {
        let along = input.moving_parting_line_angle.clone();
        (along.clone(), along)
    } else {
        let along = input.angle_one.clone();
        let mut against = if input.angle_two.is_some() {
            input.angle_two.clone()
        } else {
            None
        };
        if input.is_symmetric {
            against = along.clone();
        }
        (along, against)
    };

    // Each request angle must lie within [-π/2, π/2] (code 2).
    let along_value = request_angle_value(comp, along.as_ref())?;
    let against_value = request_angle_value(comp, against.as_ref())?;
    for value in [along_value, against_value] {
        if !(-std::f64::consts::FRAC_PI_2..=std::f64::consts::FRAC_PI_2).contains(&value) {
            return Err(FeatureError::InternalValidation(
                "the draft angle lies within a quarter turn either way",
            ));
        }
    }

    // The faces are drafted as part of the request: a draft the faces
    // cannot take fails it and leaves nothing behind.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let name = comp.next_feature_name(FeatureClass::Draft);
    let run = crate::draft_compute::DraftRun {
        faces: input.input_faces.clone(),
        plane: input.plane,
        chain: input.is_tangent_chain,
        flipped: input.is_direction_flipped,
        sides: request_sides,
        along: along_value,
        against: against_value,
        mode: input.fixed_plane_angle_mode,
        parting: (input.draft_type == DraftFeatureTypes::PartingLineDraftFeatureType).then(|| {
            crate::draft_compute::Parting {
                chained: input.parting_line_is_chained,
                curves: input.parting_line_curves.clone(),
                moving: (input.parting_line_type == PartingLineTypes::MovingPartingLineType)
                    .then_some(input.moving_parting_line_direction),
                fixed: input.moving_parting_line_fixed_edges.clone(),
            }
        }),
    };
    let planned = crate::draft_compute::plan_draft(comp, &inputs, &run, &name)?;

    // The request executes: the §24.6 role parameters are allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Draft, DRAFT_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Draft, DRAFT_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its readbacks
    // return null.
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh draft feature is not live",
                ));
            }
        };
        // `Angle1` holds the along angle, `Angle2` the against angle.
        for (pid, value) in param_ids.iter().zip([along_value, against_value]) {
            comp.write_value(*pid, &ValueInput::Real(value));
        }
        let mut state = DraftState::new(input);
        state.request_sides = request_sides;
        state.apply_request(along, against);
        state.set_param_ids(param_ids);
        comp.set_draft_state(id, state);
        comp.set_feature_inputs(id, inputs);
        crate::body_ops::apply_planned(comp, id, planned)?;
    } else if let Some(outcome) = planned {
        crate::body_ops::apply_bodies(comp, outcome);
    }

    Ok(id)
}

/// The value of a request angle in radians: an unset angle is 0.
fn request_angle_value(comp: &Component, angle: Option<&ValueInput>) -> Result<f64, FeatureError> {
    Ok(match angle {
        None => 0.0,
        Some(ValueInput::Real(v)) => *v,
        Some(ValueInput::Expression(text)) => {
            let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
            comp.params().evaluate(text, "rad", &context)?
        }
    })
}

/// The request direction type and the two request angles of a stored
/// draft (the §11.2 rules `add` applies).
fn settle_request(
    state: &DraftState,
) -> (DraftRequestSides, Option<ValueInput>, Option<ValueInput>) {
    let sides = if state.two_angles {
        DraftRequestSides::TwoSides
    } else if state.is_symmetric {
        DraftRequestSides::Symmetric
    } else {
        DraftRequestSides::OneSide
    };
    if state.draft_type == DraftFeatureTypes::PartingLineDraftFeatureType
        && state.parting_line_type == PartingLineTypes::MovingPartingLineType
    {
        let along = state.moving_parting_line_angle.clone();
        return (sides, along.clone(), along);
    }
    let along = state.angle_one.clone();
    let against = if state.is_symmetric {
        along.clone()
    } else {
        state.angle_two.clone()
    };
    (sides, along, against)
}

/// Settles a stored draft's request again after an angle or type edit:
/// the request angles and the `Angle1`/`Angle2` parameters follow.
fn resettle(comp: &mut Component, feature: FeatureId) -> Result<(), FeatureError> {
    let Some(state) = comp.draft_state(feature).cloned() else {
        return Ok(());
    };
    let (sides, along, against) = settle_request(&state);
    let along_value = request_angle_value(comp, along.as_ref())?;
    let against_value = request_angle_value(comp, against.as_ref())?;
    for (pid, value) in state.param_ids.iter().zip([along_value, against_value]) {
        comp.write_value(*pid, &ValueInput::Real(value));
    }
    if let Some(s) = comp.draft_state_mut(feature) {
        s.request_sides = sides;
        s.apply_request(along, against);
    }
    Ok(())
}

/// Recomputes a draft feature after an edit: the angles are read from the
/// `Angle1`/`Angle2` parameters.
pub(crate) fn recompute_draft(comp: &mut Component, feature: FeatureId) {
    let Some(state) = comp.draft_state(feature).cloned() else {
        return;
    };
    let value = |k: usize| {
        state
            .param_ids
            .get(k)
            .and_then(|id| {
                let context =
                    cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
                comp.params().value(*id, &context).ok()
            })
            .unwrap_or(0.0)
    };
    let run = crate::draft_compute::DraftRun {
        faces: state.input_faces.clone(),
        plane: state.plane,
        chain: state.is_tangent_chain,
        flipped: state.is_direction_flipped,
        sides: state.request_sides,
        along: value(0),
        against: value(1),
        mode: state.fixed_plane_angle_mode,
        parting: (state.draft_type == DraftFeatureTypes::PartingLineDraftFeatureType).then(|| {
            crate::draft_compute::Parting {
                chained: state.parting_line_is_chained,
                curves: state.parting_line_curves.clone(),
                moving: (state.parting_line_type == PartingLineTypes::MovingPartingLineType)
                    .then_some(state.moving_parting_line_direction),
                fixed: state.moving_parting_line_fixed_edges.clone(),
            }
        }),
    };
    let name = comp
        .feature(feature)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    crate::body_ops::recompute_with(comp, feature, |comp, inputs| {
        crate::draft_compute::plan_draft(comp, inputs, &run, &name)
    });
}

// ---------------------------------------------------------------------------
// The feature view (§11.3)
// ---------------------------------------------------------------------------

/// The `DraftFeature` readback surface (§11.3).
#[derive(Clone, Copy, Debug)]
pub struct DraftFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> DraftFeature<'a> {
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

    fn state(&self) -> Option<&'a DraftState> {
        self.comp.draft_state(self.feature)
    }

    /// `inputFaces` (get [RB], §11.3 + §1.6): the gated entity-list getter —
    /// code 3 when the marker is not immediately before the feature.
    pub fn input_faces(&self) -> Result<&'a [FaceId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state().map_or(&[], DraftState::input_faces))
    }

    /// `plane` (get, §11.3): null for non-parametric.
    #[must_use]
    pub fn plane(&self) -> Option<DraftPlane> {
        self.state().and_then(|s| s.plane)
    }

    /// `isTangentChain` (get, §11.3): default true.
    #[must_use]
    pub fn is_tangent_chain(&self) -> Option<bool> {
        self.state().map(|s| s.is_tangent_chain)
    }

    /// `isDirectionFlipped` (get, §11.3).
    #[must_use]
    pub fn is_direction_flipped(&self) -> Option<bool> {
        self.state().map(|s| s.is_direction_flipped)
    }

    /// `draftType` (get, PREVIEW §11.3).
    #[must_use]
    pub fn draft_type(&self) -> Option<DraftFeatureTypes> {
        self.state().map(|s| s.draft_type)
    }

    /// `partingLineType` (get, PREVIEW §11.3): Fixed by default; it carries no
    /// meaning unless the draft type is PartingLine.
    #[must_use]
    pub fn parting_line_type(&self) -> Option<PartingLineTypes> {
        self.state().map(|s| s.parting_line_type)
    }

    /// `movingPartingLineDirection` (get, PREVIEW §11.3): Both angles by
    /// default.
    #[must_use]
    pub fn moving_parting_line_direction(&self) -> Option<MovingPartingLineDirections> {
        self.state().map(|s| s.moving_parting_line_direction)
    }

    /// The moving-parting-line angle (§11.2/§11.3): the angle the moving parting
    /// line drafts at. It **replaces** any angle set by `setSingleAngle`/
    /// `setTwoAngles` at `add`; the feature-side type switches preserve it (no
    /// angle argument, §11.3). Null when no angle was set or for non-parametric.
    #[must_use]
    pub fn moving_parting_line_angle(&self) -> Option<&ValueInput> {
        self.state()
            .and_then(|s| s.moving_parting_line_angle.as_ref())
    }

    /// `partingLineCurves` (get [RB], §11.3 + §1.6): the gated entity-list
    /// getter.
    pub fn parting_line_curves(&self) -> Result<&'a [DraftPartingCurve], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state().map_or(&[], |s| &s.parting_line_curves))
    }

    /// `movingPartingLineFixedEdges` (get [RB], §11.3 + §1.6): the gated
    /// entity-list getter.
    pub fn moving_parting_line_fixed_edges(&self) -> Result<&'a [EdgeId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self
            .state()
            .map_or(&[], |s| &s.moving_parting_line_fixed_edges))
    }

    /// `fixedPlaneAngleMode` (get/set, PREVIEW §11.3): Relative by default.
    #[must_use]
    pub fn fixed_plane_angle_mode(&self) -> Option<FixedPlaneAngleModes> {
        self.state().map(|s| s.fixed_plane_angle_mode)
    }

    /// `draftDefinition -> ExtentDefinition` (§11.3): **null for
    /// non-parametric**. A parametric draft carries an AngleExtentDefinition
    /// (single angle: the request is one-sided or symmetric) or a
    /// TwoSidesAngleExtentDefinition (two sides). The angles are the §24.6 role
    /// parameters (`Angle1`, `Angle2`). Editing the definition recomputes the
    /// draft; the edit path through the extent object is not wired at this
    /// layer.
    #[must_use]
    pub fn draft_definition(&self) -> Option<ExtentDefinition> {
        let state = self.state()?;
        let angle_one = state.param_ids.first().copied();
        let angle_two = state.param_ids.get(1).copied();
        let kind = if state.request_sides == DraftRequestSides::TwoSides {
            ExtentKindData::TwoSidesAngle {
                angle_one,
                angle_two,
            }
        } else {
            ExtentKindData::Angle {
                symmetric: state.request_sides == DraftRequestSides::Symmetric,
                angle: angle_one,
            }
        };
        Some(ExtentDefinition {
            parent: Some(self.feature),
            kind,
        })
    }

    /// The request direction type settled at `add` (§11.2): one side, two sides
    /// or symmetric. Null for non-parametric.
    #[must_use]
    pub fn request_sides(&self) -> Option<DraftRequestSides> {
        self.state().map(DraftState::request_sides)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§11.3): every setter and type switch fails in a
    // **direct** design; the settled order (§24.7 DraftFeature row) is a null
    // argument first, then the direct-design rejection, then the roll-back
    // gate (§1.6).
    // -----------------------------------------------------------------------

    /// The direct-design rejection (code 3): every setter and type switch of an
    /// existing draft fails in a direct design (§24.7).
    fn reject_direct(comp: &Component) -> Result<(), FeatureError> {
        if comp.is_parametric_component() {
            Ok(())
        } else {
            Err(FeatureError::InvalidArgument(
                "the draft members are not valid in a direct design",
            ))
        }
    }

    /// `inputFaces` (set [RB], §11.3): the gate first (§1.6).
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Vec<FaceId>,
    ) -> Result<(), FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.input_faces = faces;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(())
    }

    /// `plane` (set [RB on set], §11.3): the gate first (§1.6).
    pub fn set_plane(
        comp: &mut Component,
        feature: FeatureId,
        plane: DraftPlane,
    ) -> Result<(), FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.plane = Some(plane);
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(())
    }

    /// `isTangentChain` (set [RB on set], §11.3): the gate first (§1.6).
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        is_tangent_chain: bool,
    ) -> Result<(), FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.is_tangent_chain = is_tangent_chain;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(())
    }

    /// `isDirectionFlipped` (set [RB on set], §11.3): the gate first (§1.6).
    pub fn set_is_direction_flipped(
        comp: &mut Component,
        feature: FeatureId,
        is_direction_flipped: bool,
    ) -> Result<(), FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.is_direction_flipped = is_direction_flipped;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(())
    }

    /// `setSingleAngle(isSymmetric, angle)` [RB] (§11.3): a null argument first,
    /// then the direct-design rejection, then the gate (§24.7 order). The
    /// storage rules are the §11.2 input rules.
    ///
    /// # Errors
    /// Code 3 for a null angle, in a direct design, or when the feature cannot
    /// be edited (§24.7).
    pub fn set_single_angle(
        comp: &mut Component,
        feature: FeatureId,
        is_symmetric: bool,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(angle) = angle else {
            return Err(FeatureError::NullArgument("angle"));
        };
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.angle_one = Some(angle.clone());
            s.is_symmetric = is_symmetric;
            if is_symmetric {
                s.angle_two = Some(angle);
            }
            s.two_angles = false;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(true)
    }

    /// `setTwoAngles(angleOne, angleTwo)` [RB] (§11.3): a null argument first
    /// (angle one checked first, §24.7), then the direct-design rejection, then
    /// the gate. It does not change `isSymmetric` (U-DR1).
    ///
    /// # Errors
    /// Code 3 for a null angle one, then for a null angle two, in a direct
    /// design, or when the feature cannot be edited (§24.7).
    pub fn set_two_angles(
        comp: &mut Component,
        feature: FeatureId,
        angle_one: Option<ValueInput>,
        angle_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(angle_one) = angle_one else {
            return Err(FeatureError::NullArgument("angleOne"));
        };
        let Some(angle_two) = angle_two else {
            return Err(FeatureError::NullArgument("angleTwo"));
        };
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.angle_one = Some(angle_one);
            s.angle_two = Some(angle_two);
            s.two_angles = true;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(true)
    }

    /// `setFixedPartingLineDraftFeatureType(partingLineCurves, isChained)` [RB]
    /// (§11.3): a null or empty curve list fails with code 3 (§24.7), then the
    /// direct-design rejection, then the gate.
    ///
    /// # Errors
    /// Code 3 for a null or empty curve list, in a direct design, or when the
    /// feature cannot be edited (§24.7).
    pub fn set_fixed_parting_line_draft_feature_type(
        comp: &mut Component,
        feature: FeatureId,
        parting_line_curves: Vec<DraftPartingCurve>,
        is_chained: bool,
    ) -> Result<bool, FeatureError> {
        if parting_line_curves.is_empty() {
            return Err(FeatureError::InvalidArgument(
                "the fixed parting line has no curves",
            ));
        }
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.draft_type = DraftFeatureTypes::PartingLineDraftFeatureType;
            s.parting_line_type = PartingLineTypes::FixedPartingLineType;
            s.parting_line_curves = parting_line_curves;
            s.parting_line_is_chained = is_chained;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(true)
    }

    /// `setMovingPartingLineDraftFeatureType(partingLineCurves, isChained,
    /// direction, fixedEdges)` [RB] (§11.3): **no angle argument** — the angle
    /// is preserved through the reconfiguration (§11.3: the type switch configures
    /// the rebuilt input by updating kind, curves, fixed edges,
    /// chaining and direction without writing the angle). Then the
    /// direct-design rejection, then the gate.
    pub fn set_moving_parting_line_draft_feature_type(
        comp: &mut Component,
        feature: FeatureId,
        parting_line_curves: Vec<DraftPartingCurve>,
        is_chained: bool,
        direction: MovingPartingLineDirections,
        fixed_edges: Vec<EdgeId>,
    ) -> Result<bool, FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.draft_type = DraftFeatureTypes::PartingLineDraftFeatureType;
            s.parting_line_type = PartingLineTypes::MovingPartingLineType;
            s.moving_parting_line_direction = direction;
            s.parting_line_curves = parting_line_curves;
            s.parting_line_is_chained = is_chained;
            s.moving_parting_line_fixed_edges = fixed_edges;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(true)
    }

    /// `setFixedPlaneDraftFeatureType()` [RB] (§11.3): the pull plane intersects
    /// the model and sets the draft start. The parting-line properties stay
    /// stored (they carry no meaning for a fixed-plane draft, §11.3).
    pub fn set_fixed_plane_draft_feature_type(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.draft_type = DraftFeatureTypes::FixedPlaneDraftFeatureType;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(true)
    }

    /// `fixedPlaneAngleMode` (set, PREVIEW §11.3): a setter on an existing
    /// feature, so it fails in a direct design (§24.7) and runs the gate
    /// (§1.6: nearly every setter of an existing feature).
    pub fn set_fixed_plane_angle_mode(
        comp: &mut Component,
        feature: FeatureId,
        mode: FixedPlaneAngleModes,
    ) -> Result<(), FeatureError> {
        Self::reject_direct(comp)?;
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.draft_state_mut(feature) {
            s.fixed_plane_angle_mode = mode;
        }
        resettle(comp, feature)?;
        recompute_draft(comp, feature);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::Component;
    use crate::error::FeatureErrorCode;
    use cw_topology::{EdgeId, FaceId};

    fn plane() -> DraftPlane {
        DraftPlane::BRepFace(FaceId::new(0))
    }

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(1), FaceId::new(2)]
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §11.2 defaults: tangent chain on, flip off, Fixed plane, Relative,
        // Both angles, Fixed parting line, no angle, isSymmetric false.
        let input = DraftFeatureInput::new();
        assert!(input.is_tangent_chain());
        assert!(!input.is_direction_flipped());
        assert_eq!(
            input.draft_type(),
            DraftFeatureTypes::FixedPlaneDraftFeatureType
        );
        assert_eq!(
            input.parting_line_type(),
            PartingLineTypes::FixedPartingLineType
        );
        assert_eq!(
            input.fixed_plane_angle_mode(),
            FixedPlaneAngleModes::FixedPlaneRelativeAngleMode
        );
        assert_eq!(
            input.moving_parting_line_direction(),
            MovingPartingLineDirections::BothAnglesMovingPartingLineDirection
        );
        assert!(!input.is_symmetric());
        assert!(input.angle_one().is_none());
        assert!(input.angle_two().is_none());

        // §11.1 null order: the null face list fails with code 3 first, then the
        // null plane (code 3).
        let err = DraftFeatures::create_input_raw(None, None, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = DraftFeatures::create_input_raw(None, Some(plane()), true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let err = DraftFeatures::create_input_raw(Some(faces()), None, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("plane")));
    }

    #[test]
    fn collection_create_input_stores_faces_plane_and_flag() {
        let input = DraftFeatures::create_input(faces(), plane(), false);
        assert_eq!(input.input_faces(), &[FaceId::new(1), FaceId::new(2)][..]);
        assert_eq!(input.plane(), Some(plane()));
        assert!(!input.is_tangent_chain());
    }

    #[test]
    fn set_single_angle_stores_angle_one_and_flag() {
        let mut input = DraftFeatureInput::new();
        // §11.2: stores the angle as angle one and the flag; with isSymmetric it
        // also stores the same angle as angle two.
        assert!(
            input
                .set_single_angle(true, Some(ValueInput::Real(0.5)))
                .unwrap()
        );
        assert_eq!(input.angle_one(), Some(&ValueInput::Real(0.5)));
        assert!(input.is_symmetric());
        assert_eq!(input.angle_two(), Some(&ValueInput::Real(0.5)));
        // A null angle fails with code 3 (§24.7).
        let err = input.set_single_angle(false, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The failed call did not change the stored state.
        assert_eq!(input.angle_one(), Some(&ValueInput::Real(0.5)));
        assert!(input.is_symmetric());
    }

    #[test]
    fn set_single_angle_without_symmetry_keeps_angle_two() {
        let mut input = DraftFeatureInput::new();
        input
            .set_two_angles(Some(ValueInput::Real(0.3)), Some(ValueInput::Real(0.7)))
            .unwrap();
        // §11.2: without isSymmetric a previously stored angle two is NOT
        // cleared; the two-angles flag is cleared.
        input
            .set_single_angle(false, Some(ValueInput::Real(0.5)))
            .unwrap();
        assert_eq!(input.angle_one(), Some(&ValueInput::Real(0.5)));
        assert_eq!(input.angle_two(), Some(&ValueInput::Real(0.7)));
        assert!(!input.is_symmetric());
        assert!(!input.two_angles);
    }

    #[test]
    fn set_two_angles_stores_both_and_leaves_is_symmetric() {
        let mut input = DraftFeatureInput::new();
        input
            .set_single_angle(true, Some(ValueInput::Real(0.5)))
            .unwrap();
        // §11.2: setTwoAngles does not change isSymmetric (U-DR1); it stores
        // both angles and sets the two-angles flag.
        assert!(
            input
                .set_two_angles(Some(ValueInput::Real(0.3)), Some(ValueInput::Real(0.7)))
                .unwrap()
        );
        assert_eq!(input.angle_one(), Some(&ValueInput::Real(0.3)));
        assert_eq!(input.angle_two(), Some(&ValueInput::Real(0.7)));
        assert!(input.is_symmetric());
        assert!(input.two_angles);
        // Null checks: angle one first, then angle two (code 3 each, §24.7).
        let err = input
            .set_two_angles(None, Some(ValueInput::Real(0.7)))
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("angleOne")));
        let err = input
            .set_two_angles(Some(ValueInput::Real(0.3)), None)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("angleTwo")));
    }

    #[test]
    fn add_derives_request_sides() {
        // Two angles → request sides 2 (two sides).
        let mut comp = Component::new();
        let mut input = DraftFeatures::create_input(faces(), plane(), true);
        input
            .set_two_angles(Some(ValueInput::Real(0.3)), Some(ValueInput::Real(0.7)))
            .unwrap();
        let id = add_draft(&mut comp, &input).unwrap();
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.request_sides(), Some(DraftRequestSides::TwoSides));
        let state = comp.draft_state(id).unwrap();
        assert_eq!(state.request_along_angle(), Some(&ValueInput::Real(0.3)));
        assert_eq!(state.request_against_angle(), Some(&ValueInput::Real(0.7)));

        // isSymmetric without the two-angles flag → request sides 3 (symmetric).
        let mut comp2 = Component::new();
        let mut input2 = DraftFeatures::create_input(faces(), plane(), true);
        input2
            .set_single_angle(true, Some(ValueInput::Real(0.5)))
            .unwrap();
        let id2 = add_draft(&mut comp2, &input2).unwrap();
        let state2 = comp2.draft_state(id2).unwrap();
        assert_eq!(state2.request_sides(), DraftRequestSides::Symmetric);
        // Symmetric overwrites the against angle with the along angle (§11.2).
        assert_eq!(state2.request_along_angle(), Some(&ValueInput::Real(0.5)));
        assert_eq!(state2.request_against_angle(), Some(&ValueInput::Real(0.5)));

        // Neither → request sides 1 (one side); the against angle stays unset.
        let mut comp3 = Component::new();
        let mut input3 = DraftFeatures::create_input(faces(), plane(), true);
        input3
            .set_single_angle(false, Some(ValueInput::Real(0.5)))
            .unwrap();
        let id3 = add_draft(&mut comp3, &input3).unwrap();
        let state3 = comp3.draft_state(id3).unwrap();
        assert_eq!(state3.request_sides(), DraftRequestSides::OneSide);
        assert_eq!(state3.request_along_angle(), Some(&ValueInput::Real(0.5)));
        assert!(state3.request_against_angle().is_none());
    }

    #[test]
    fn moving_parting_line_replaces_the_angles() {
        let mut comp = Component::new();
        let mut input = DraftFeatures::create_input(faces(), plane(), true);
        // An angle set by setSingleAngle is replaced by the moving angle (§11.2).
        input
            .set_single_angle(false, Some(ValueInput::Real(0.5)))
            .unwrap();
        input
            .set_moving_parting_line_draft_feature_type(
                vec![DraftPartingCurve::BRepEdge(EdgeId::new(1))],
                false,
                MovingPartingLineDirections::AngleAboveMovingPartingLineDirection,
                Some(ValueInput::Real(0.9)),
                Vec::new(),
            )
            .unwrap();
        let id = add_draft(&mut comp, &input).unwrap();
        let state = comp.draft_state(id).unwrap();
        // The moving angle copies to both request angles (§11.2).
        assert_eq!(state.request_along_angle(), Some(&ValueInput::Real(0.9)));
        assert_eq!(state.request_against_angle(), Some(&ValueInput::Real(0.9)));
        assert_eq!(
            state.moving_parting_line_direction,
            MovingPartingLineDirections::AngleAboveMovingPartingLineDirection
        );
        // A null angle fails with code 3 (§24.7).
        let err = input
            .set_moving_parting_line_draft_feature_type(
                vec![DraftPartingCurve::BRepEdge(EdgeId::new(1))],
                false,
                MovingPartingLineDirections::AngleAboveMovingPartingLineDirection,
                None,
                Vec::new(),
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn add_without_angle_does_not_fail() {
        // §11.2: add without any angle does not fail; the request angles are 0
        // (modelled as unset), and a zero taper leaves the body unchanged.
        let mut comp = Component::new();
        let input = DraftFeatures::create_input(faces(), plane(), true);
        let id = add_draft(&mut comp, &input).unwrap();
        let state = comp.draft_state(id).unwrap();
        assert_eq!(state.request_sides(), DraftRequestSides::OneSide);
        assert!(state.request_along_angle().is_none());
        assert!(state.request_against_angle().is_none());
    }

    #[test]
    fn draft_definition_maps_single_and_two_sides() {
        // Two sides → TwoSidesAngleExtentDefinition.
        let mut comp = Component::new();
        let mut input = DraftFeatures::create_input(faces(), plane(), true);
        input
            .set_two_angles(Some(ValueInput::Real(0.3)), Some(ValueInput::Real(0.7)))
            .unwrap();
        let id = add_draft(&mut comp, &input).unwrap();
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        let def = feature.draft_definition().unwrap();
        assert_eq!(def.parent_feature(), Some(id));
        match def.kind() {
            ExtentKindData::TwoSidesAngle {
                angle_one,
                angle_two,
            } => {
                assert!(angle_one.is_some());
                assert!(angle_two.is_some());
            }
            other => panic!("expected TwoSidesAngle, got {other:?}"),
        }

        // Single angle → AngleExtentDefinition, not symmetric.
        let mut comp2 = Component::new();
        let mut input2 = DraftFeatures::create_input(faces(), plane(), true);
        input2
            .set_single_angle(false, Some(ValueInput::Real(0.5)))
            .unwrap();
        add_draft(&mut comp2, &input2).unwrap();
        let feature2 = DraftFeatures::new(&comp2).item(0).unwrap();
        match feature2.draft_definition().unwrap().kind() {
            ExtentKindData::Angle { symmetric, angle } => {
                assert!(!symmetric);
                assert!(angle.is_some());
            }
            other => panic!("expected Angle, got {other:?}"),
        }

        // Symmetric → AngleExtentDefinition with symmetric true.
        let mut comp3 = Component::new();
        let mut input3 = DraftFeatures::create_input(faces(), plane(), true);
        input3
            .set_single_angle(true, Some(ValueInput::Real(0.5)))
            .unwrap();
        add_draft(&mut comp3, &input3).unwrap();
        let feature3 = DraftFeatures::new(&comp3).item(0).unwrap();
        match feature3.draft_definition().unwrap().kind() {
            ExtentKindData::Angle { symmetric, .. } => assert!(symmetric),
            other => panic!("expected Angle, got {other:?}"),
        }
    }

    #[test]
    fn direct_designs_have_no_state_and_reject_setters() {
        let mut comp = Component::new_direct();
        let input = DraftFeatures::create_input(faces(), plane(), true);
        let id = add_draft(&mut comp, &input).unwrap();
        // §11.3: direct features have no state; the readbacks return null.
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        assert!(feature.plane().is_none());
        assert!(feature.draft_definition().is_none());
        assert!(feature.request_sides().is_none());
        assert!(feature.moving_parting_line_angle().is_none());
        // §24.7: every setter and type switch fails in a direct design (code 3).
        let err = DraftFeature::set_single_angle(&mut comp, id, false, Some(ValueInput::Real(0.5)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = DraftFeature::set_plane(&mut comp, id, plane()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = DraftFeature::set_fixed_plane_draft_feature_type(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The null argument runs BEFORE the direct-design rejection (§24.7
        // order): a null angle fails with code 3 even in a direct design.
        let err = DraftFeature::set_single_angle(&mut comp, id, false, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("angle")));
    }

    #[test]
    fn feature_setters_run_the_null_check_then_the_gate() {
        let mut comp = Component::new();
        let input = DraftFeatures::create_input(faces(), plane(), true);
        let id = add_draft(&mut comp, &input).unwrap();
        // §24.7 order: the null argument first — a null angle fails with code 3
        // even when the feature is not rolled back.
        let err = DraftFeature::set_single_angle(&mut comp, id, false, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Then the roll-back gate (§1.6): code 3 when not rolled back.
        let err = DraftFeature::set_single_angle(&mut comp, id, false, Some(ValueInput::Real(0.5)))
            .unwrap_err();
        assert!(matches!(err, FeatureError::NotRolledBack));
        // Rolled to the feature: the setters succeed and store.
        comp.roll_to(id).unwrap();
        assert!(
            DraftFeature::set_single_angle(&mut comp, id, false, Some(ValueInput::Real(0.5)))
                .unwrap()
        );
        assert!(
            DraftFeature::set_two_angles(
                &mut comp,
                id,
                Some(ValueInput::Real(0.3)),
                Some(ValueInput::Real(0.7))
            )
            .unwrap()
        );
        assert!(DraftFeature::set_is_tangent_chain(&mut comp, id, false).is_ok());
        assert!(DraftFeature::set_is_direction_flipped(&mut comp, id, true).is_ok());
        assert!(DraftFeature::set_input_faces(&mut comp, id, vec![FaceId::new(9)]).is_ok());
        assert!(DraftFeature::set_plane(&mut comp, id, plane()).is_ok());
        assert!(
            DraftFeature::set_fixed_plane_angle_mode(
                &mut comp,
                id,
                FixedPlaneAngleModes::FixedPlaneAbsoluteAngleMode
            )
            .is_ok()
        );
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.is_tangent_chain(), Some(false));
        assert_eq!(feature.is_direction_flipped(), Some(true));
        assert_eq!(
            feature.fixed_plane_angle_mode(),
            Some(FixedPlaneAngleModes::FixedPlaneAbsoluteAngleMode)
        );
        assert_eq!(feature.input_faces().unwrap(), &[FaceId::new(9)][..]);
    }

    #[test]
    fn parting_line_properties_are_gated_getters() {
        let mut comp = Component::new();
        let mut input = DraftFeatures::create_input(faces(), plane(), true);
        input
            .set_moving_parting_line_draft_feature_type(
                vec![DraftPartingCurve::BRepEdge(EdgeId::new(1))],
                true,
                MovingPartingLineDirections::BothAnglesMovingPartingLineDirection,
                Some(ValueInput::Real(0.9)),
                vec![EdgeId::new(5)],
            )
            .unwrap();
        let id = add_draft(&mut comp, &input).unwrap();
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        // §1.6: the entity-list getters are gated — code 3 when the marker is
        // not immediately before the feature.
        assert_eq!(
            feature.parting_line_curves().unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            feature
                .moving_parting_line_fixed_edges()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            feature.input_faces().unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        comp.roll_to(id).unwrap();
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.parting_line_curves().unwrap(),
            &[DraftPartingCurve::BRepEdge(EdgeId::new(1))][..]
        );
        assert_eq!(
            feature.moving_parting_line_fixed_edges().unwrap(),
            &[EdgeId::new(5)][..]
        );
        assert_eq!(feature.input_faces().unwrap(), &faces()[..]);
        // The feature-side moving type switch has NO angle argument (§11.3) and
        // preserves the angle.
        assert!(
            DraftFeature::set_moving_parting_line_draft_feature_type(
                &mut comp,
                id,
                vec![DraftPartingCurve::BRepEdge(EdgeId::new(2))],
                false,
                MovingPartingLineDirections::AngleBelowMovingPartingLineDirection,
                Vec::new(),
            )
            .unwrap()
        );
        let feature = DraftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.moving_parting_line_angle(),
            Some(&ValueInput::Real(0.9))
        );
        assert_eq!(
            feature.moving_parting_line_direction(),
            Some(MovingPartingLineDirections::AngleBelowMovingPartingLineDirection)
        );
        assert_eq!(
            feature.parting_line_curves().unwrap(),
            &[DraftPartingCurve::BRepEdge(EdgeId::new(2))][..]
        );
    }

    #[test]
    fn fixed_parting_line_type_setter_rejects_empty() {
        let mut input = DraftFeatureInput::new();
        // §24.7: a null or empty curve list fails with code 3.
        let err = input
            .set_fixed_parting_line_draft_feature_type(None, false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = input
            .set_fixed_parting_line_draft_feature_type(Some(Vec::new()), false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input
            .set_fixed_parting_line_draft_feature_type(
                Some(vec![DraftPartingCurve::BRepEdge(EdgeId::new(1))]),
                true,
            )
            .unwrap();
        assert_eq!(
            input.draft_type(),
            DraftFeatureTypes::PartingLineDraftFeatureType
        );
        assert_eq!(
            input.parting_line_type(),
            PartingLineTypes::FixedPartingLineType
        );
        assert!(input.parting_line_is_chained);
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let input = DraftFeatures::create_input(faces(), plane(), true);
        let id = add_draft(&mut comp, &input).unwrap();
        let features = DraftFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        let name = feature.feature().unwrap().name().to_owned();
        assert!(features.item_by_name(&name).is_some());
        assert!(features.item_by_name("Draft99").is_none());
        // Index out of range → code 3 (§1.2).
        assert_eq!(
            features.item(1).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }
}
