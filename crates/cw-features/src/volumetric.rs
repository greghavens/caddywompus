//! The three volumetric feature families (M-Z §19, PREVIEW):
//! `VolumetricModelFeatures`, `VolumetricCustomFeatures` and
//! `VolumetricModelToMeshFeatures`, with their feature views and inputs.
//!
//! §19 is confirmed, so the defaults and failure codes below are the settled ones:
//!
//! - Refinement presets (§19.3, RESOLVED): High=resolution 256, Medium=128,
//!   Low=64; Custom uses 1024 when the input element size is missing or not
//!   positive, else the side resolution for the element size clamped to
//!   [32, 1024] (the element size and the side resolution convert into each
//!   other). The computed element size needs the model's bounding box
//!   (the volume bounds), which the volume layer owns — not modelled here
//!   (CF-204); the presets are recorded so the compute wiring (item 9) can
//!   reach them.
//! - Both enum setters fail out of range with **code 2** (InternalValidation)
//!   — the §19 explicit override of the §24.7 general rule of code 3.
//! - Confirmed input defaults (§19.3): refinementType Low, meshingApproach
//!   Advanced, isVolumetricModelRemoved true, isSmallShellsRemoved **false**,
//!   isComputeSuspended false, elementSize unset (the input constructor
//!   leaves it null), smallShellThreshold 0.02 (the input
//!   constructor creates `ValueInput.createByReal(0.02)`).
//! - Failure sites: boundaryBody setter (null=code 2, wrong
//!   kind=code 3); model creation helper (boundary body never
//!   set 3, body component differs 3, body already has a volumetric model 3);
//!   custom input constructor (null entity=code 3; a setter failure during
//!   construction raises code 2, but a code-3 record the setter already made is
//!   kept — the §1.2 last-error rule); custom add (null input 3, boundary
//!   body never set 3, direct-design mode 3 — custom volumetric exists only
//!   in parametric designs, boundary body already carries a custom feature
//!   3, at most one custom per body); to-mesh
//!   volumetricModel setter (null/wrong type=code 2, valid but not
//!   rolled back=code 3); elementSize setter (null 3, not
//!   strictly > 0 → 3); smallShellThreshold setter (only 0 < value
//!   < 1; 0/1/negatives/null → 3); the creation helper
//!   re-checks the threshold against the closed range [0, 1] only when
//!   isSmallShellsRemoved is true; the refinement edit requires
//!   rollback and the getter reconstructs the resolution from the
//!   size (64→Low, 128→Medium, 256→High, else Custom — the enum need not
//!   round-trip; the getter fails code 2 for a missing worker and code 3 for a
//!   missing model before conversion).
//! - The license gate at creation is EXCLUDED (cloud licensing, GOALS.md):
//!   caddywompus always allows the three families, so the model never runs the
//!   license branch (§19).
//! - The same-component checks (a boundary body or volumetric model must lie in
//!   the collection's component: code 3 for the model feature, code 2 for the
//!   to-mesh feature) resolve through the component's own asset tables
//!   (`record_boundary_body` / `record_volumetric_model` register an asset,
//!   `forget_boundary_body` / `forget_volumetric_model` unregister it when the
//!   asset is deleted): the crate id types carry no component qualification,
//!   so the owning component holds the handles of its arena (finding 4). Two
//!   components that each register the same raw index keep their own
//!   ownership, the tables die with their component, and a deleted asset no
//!   longer resolves. A BRep boundary body must also be present in the current
//!   timeline state (a body an active Remove has removed is absent, §3.5). An
//!   unregistered, foreign, deleted or removed handle fails with the settled
//!   code. The handle itself carries no arena identity: a colliding foreign
//!   handle can still resolve as local (CF-232). The internal component/asset
//!   checks (code 2) stay unmodelled — the tables stand in for them (CF-203).
//! - `VolumetricModel` is typed `core::Base` in the fusion headers; the model
//!   carries it as a raw `u64` handle (the derive `MeshBody(u64)` precedent,
//!   CF-165) and `meshBody` stays unset until the compute wiring (CF-205).
//! - §23.3 has no volumetric rows: the default-name keys below are provisional
//!   (the Revolve precedent, CF-201). §24.6 and §24.7 have no volumetric rows
//!   either: the to-mesh roles are provisional (CF-202) and the failure lists
//!   come from §19 alone.

use cw_topology::BodyId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The boundary-body and volumetric-model ownership (finding 4)
// ---------------------------------------------------------------------------

/// Records that `body` lies in `comp` (the topology or mesh layer's
/// body-creation event; the API layer only resolves). The ownership lives in
/// the component's own asset tables ([`Component::register_body`],
/// [`Component::register_mesh_body`]), so it is scoped to the arena that owns
/// the body, is dropped with the component and never grows a process-wide
/// table.
pub fn record_boundary_body(comp: &mut Component, body: VolumetricBoundaryBody) {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.register_body(body),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.register_mesh_body(mesh),
    }
}

/// Forgets `body` in `comp` (the body-deletion event): a deleted body no
/// longer resolves as lying in the component. Returns whether it was
/// registered.
pub fn forget_boundary_body(comp: &mut Component, body: VolumetricBoundaryBody) -> bool {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.unregister_body(body),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.unregister_mesh_body(mesh),
    }
}

/// Whether `body` resolves as a live body of `comp` in the current timeline
/// state (the same-component resolution): a BRep body must be registered in
/// the component and not removed by an active Remove (§3.5,
/// [`Component::resolve_body`]); a mesh body must be registered.
fn body_resolves(comp: &Component, body: VolumetricBoundaryBody) -> bool {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.resolve_body(body).is_some(),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.owns_mesh_body(mesh),
    }
}

/// Records that the volumetric model `model` lies in `comp` (the volume
/// layer's model-creation event), in the component's own asset table
/// ([`Component::register_volumetric_model`]).
pub fn record_volumetric_model(comp: &mut Component, model: u64) {
    comp.register_volumetric_model(model);
}

/// Forgets the volumetric model `model` in `comp` (the model-deletion event).
/// Returns whether it was registered.
pub fn forget_volumetric_model(comp: &mut Component, model: u64) -> bool {
    comp.unregister_volumetric_model(model)
}

// ---------------------------------------------------------------------------
// The enumerations (§19.3)
// ---------------------------------------------------------------------------

/// The volumetric mesh refinement types (§19.3): the target side resolution
/// presets. The default is **Low** (confirmed).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricMeshRefinementTypes {
    /// `VolumetricMeshRefinementHighType` (resolution 256).
    High = 0,
    /// `VolumetricMeshRefinementMediumType` (resolution 128).
    Medium = 1,
    /// `VolumetricMeshRefinementLowType` (resolution 64); the input default.
    Low = 2,
    /// `VolumetricMeshRefinementCustomType` (the input element size).
    Custom = 3,
}

impl VolumetricMeshRefinementTypes {
    /// The raw API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API value; out of range fails with code 2
    /// (InternalValidation) — the §19 explicit override of the §24.7 general
    /// rule (the range column reads "0..3; any other value fails with code 2
    /// (internal validation), not 3").
    pub fn from_api_value(value: i32) -> Result<Self, FeatureError> {
        match value {
            0 => Ok(Self::High),
            1 => Ok(Self::Medium),
            2 => Ok(Self::Low),
            3 => Ok(Self::Custom),
            _ => Err(FeatureError::InternalValidation(
                "the volumetric refinement type is out of range",
            )),
        }
    }
}

/// The volumetric meshing approach types (§19.3). The default is **Advanced**
/// (confirmed).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricMeshingApproachTypes {
    /// `VolumetricMeshingAdvancedType` (default).
    Advanced = 0,
    /// `VolumetricMeshingOriginalType`.
    Original = 1,
}

impl VolumetricMeshingApproachTypes {
    /// The raw API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API value; out of range fails with code 2
    /// (InternalValidation) — the §19 explicit override (§19.3: "0..1; other
    /// values fail with code 2").
    pub fn from_api_value(value: i32) -> Result<Self, FeatureError> {
        match value {
            0 => Ok(Self::Advanced),
            1 => Ok(Self::Original),
            _ => Err(FeatureError::InternalValidation(
                "the volumetric meshing approach is out of range",
            )),
        }
    }
}

// ---------------------------------------------------------------------------
// The boundary body and the custom entity (§19)
// ---------------------------------------------------------------------------

/// The boundary body a volumetric feature attaches to (§19): a BRep body or a
/// mesh body. `MeshBody` has no crate id type; it is carried as a raw `u64`
/// handle (the derive `MeshBody(u64)` precedent, CF-165 — the raw representation
/// is unsettled).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricBoundaryBody {
    /// A BRep body.
    BRepBody(BodyId),
    /// A mesh body (no crate id type; raw handle, CF-165).
    MeshBody(u64),
}

/// The entity a custom-feature input is built from (§19.2 `createInput`): a
/// `VolumetricModel` (raw handle, CF-165) or a boundary body that already has a
/// volumetric model. The input constructor dispatches the entity
/// to the `volumetricModel` or the `boundaryBody` setter by runtime type; a
/// null entity fails with code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricCustomEntity {
    /// A volumetric model (raw handle, CF-165).
    VolumetricModel(u64),
    /// A boundary body (§19.2: the body must already have a volumetric model —
    /// the modelled reading scans the model features' states for it, CF-203).
    BoundaryBody(VolumetricBoundaryBody),
}

// ---------------------------------------------------------------------------
// The input objects (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The `VolumetricModelFeatureInput` (§19.1): constructed by
/// [`VolumetricModelFeatures::create_input`](crate::VolumetricModelFeatures::create_input).
/// The single field is `boundaryBody` (RW); the setter fails a
/// null value with code **2** and a value that is not a BRepBody or MeshBody
/// (or whose object path cannot be obtained) with code 3 — the kind check is
/// unrepresentable here, the enum only carries the two valid kinds.
#[derive(Clone, Debug)]
pub struct VolumetricModelFeatureInput {
    boundary_body: Option<VolumetricBoundaryBody>,
}

impl Default for VolumetricModelFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl VolumetricModelFeatureInput {
    /// The constructor shape (§19.1): no boundary body set. Crate-internal in
    /// spirit (the `createInput` factory is the documented path), kept public
    /// like the web input's.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            boundary_body: None,
        }
    }

    /// `boundaryBody` (get, §19.1 RW): the stored boundary body, null until
    /// set.
    #[must_use]
    pub const fn boundary_body(&self) -> Option<&VolumetricBoundaryBody> {
        self.boundary_body.as_ref()
    }

    /// `boundaryBody` (set, §19.1 RW): a null value fails with
    /// code **2** (the confirmed override of the §24.7 general null rule).
    /// The wrong-kind rejection (code 3) is unrepresentable: the enum only
    /// carries the two valid kinds.
    ///
    /// # Errors
    /// Code 2 for a null boundary body.
    pub fn set_boundary_body(
        &mut self,
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<(), FeatureError> {
        let Some(boundary_body) = boundary_body else {
            return Err(FeatureError::InternalValidation("boundaryBody"));
        };
        self.boundary_body = Some(boundary_body);
        Ok(())
    }
}

/// The `VolumetricCustomFeatureInput` (§19.2): constructed by
/// [`VolumetricCustomFeatures::create_input`](crate::VolumetricCustomFeatures::create_input)
/// (the constructor dispatches the entity by runtime type; a null
/// entity fails with code 3). Both fields are RW. The null rejection of the
/// `volumetricModel` setter is a modelled reading (CF-208): §19 lists no code
/// for it; the code 2 follows the §19 `volumetricModel` convention.
#[derive(Clone, Debug)]
pub struct VolumetricCustomFeatureInput {
    boundary_body: Option<VolumetricBoundaryBody>,
    volumetric_model: Option<u64>,
}

impl Default for VolumetricCustomFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl VolumetricCustomFeatureInput {
    /// The constructor shape (§19.2): nothing set; the entity is handed to the
    /// setters by the `createInput` factory.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            boundary_body: None,
            volumetric_model: None,
        }
    }

    /// `boundaryBody` (get, §19.2 RW): the stored boundary body.
    #[must_use]
    pub const fn boundary_body(&self) -> Option<&VolumetricBoundaryBody> {
        self.boundary_body.as_ref()
    }

    /// `boundaryBody` (set, §19.2 RW): the same setter shape as the model
    /// input's: a null value fails with code **2**.
    ///
    /// # Errors
    /// Code 2 for a null boundary body.
    pub fn set_boundary_body(
        &mut self,
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<(), FeatureError> {
        let Some(boundary_body) = boundary_body else {
            return Err(FeatureError::InternalValidation("boundaryBody"));
        };
        self.boundary_body = Some(boundary_body);
        Ok(())
    }

    /// `volumetricModel` (get, §19.2 RW): the stored model handle (raw `u64`,
    /// CF-165).
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }

    /// `volumetricModel` (set, §19.2 RW): a null value fails with code **2**
    /// (modelled reading, CF-208 — §19 lists no code for this input setter;
    /// the code follows the §19 `volumetricModel` convention).
    ///
    /// # Errors
    /// Code 2 for a null model.
    pub fn set_volumetric_model(&mut self, model: Option<u64>) -> Result<(), FeatureError> {
        let Some(model) = model else {
            return Err(FeatureError::InternalValidation("volumetricModel"));
        };
        self.volumetric_model = Some(model);
        Ok(())
    }
}

/// The `VolumetricModelToMeshFeatureInput` (§19.3): constructed by
/// [`VolumetricModelToMeshFeatures::create_input`](crate::VolumetricModelToMeshFeatures::create_input).
///
/// The confirmed defaults (§19.3, the input constructor):
/// refinementType **Low**, meshingApproach **Advanced**,
/// isVolumetricModelRemoved **true**, isSmallShellsRemoved **false**,
/// isComputeSuspended **false**, elementSize **unset** (the constructor leaves
/// it null), smallShellThreshold **0.02** (the constructor creates
/// `ValueInput.createByReal(0.02)`).
#[derive(Clone, Debug)]
pub struct VolumetricModelToMeshFeatureInput {
    volumetric_model: Option<u64>,
    refinement_type: VolumetricMeshRefinementTypes,
    element_size: Option<ValueInput>,
    meshing_approach: VolumetricMeshingApproachTypes,
    is_volumetric_model_removed: bool,
    is_small_shells_removed: bool,
    small_shell_threshold: ValueInput,
    is_compute_suspended: bool,
}

impl Default for VolumetricModelToMeshFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl VolumetricModelToMeshFeatureInput {
    /// The constructor shape (§19.3): the confirmed
    /// defaults; the element size stays null and the threshold is `0.02`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            volumetric_model: None,
            refinement_type: VolumetricMeshRefinementTypes::Low,
            element_size: None,
            meshing_approach: VolumetricMeshingApproachTypes::Advanced,
            is_volumetric_model_removed: true,
            is_small_shells_removed: false,
            small_shell_threshold: ValueInput::Real(0.02),
            is_compute_suspended: false,
        }
    }

    /// `volumetricModel` (get, §19.3): the stored model handle (raw `u64`,
    /// CF-165), set by `createInput`.
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }

    /// `volumetricModel` (set, §19.3 RW): a null value fails with code **2**
    /// (modelled reading, CF-208 — the code follows the §19 `volumetricModel`
    /// convention; the feature-side setter uses code 2 for null or
    /// a wrong type).
    ///
    /// # Errors
    /// Code 2 for a null model.
    pub fn set_volumetric_model(&mut self, model: Option<u64>) -> Result<(), FeatureError> {
        let Some(model) = model else {
            return Err(FeatureError::InternalValidation("volumetricModel"));
        };
        self.volumetric_model = Some(model);
        Ok(())
    }

    /// `refinementType` (get, §19.3): the refinement type; **Low** by default.
    #[must_use]
    pub const fn refinement_type(&self) -> VolumetricMeshRefinementTypes {
        self.refinement_type
    }

    /// `refinementType` (set, §19.3): the raw API value; any value outside
    /// 0..=3 fails with code **2** (the §19 explicit override of the §24.7
    /// general rule).
    ///
    /// # Errors
    /// Code 2 for an out-of-range value.
    pub fn set_refinement_type(&mut self, value: i32) -> Result<(), FeatureError> {
        self.refinement_type = VolumetricMeshRefinementTypes::from_api_value(value)?;
        Ok(())
    }

    /// `elementSize` (get, §19.3): the stored ValueInput; **unset** on a fresh
    /// input (the getter returns the stored ValueInput without an
    /// error). Used only when the refinement type is Custom.
    #[must_use]
    pub const fn element_size(&self) -> Option<&ValueInput> {
        self.element_size.as_ref()
    }

    /// `elementSize` (set, §19.3): a null ValueInput fails with
    /// code 3; a value that is not strictly > 0 fails with code 3. The
    /// positivity check runs on real values only — an expression cannot be
    /// evaluated at this layer (CF-208).
    ///
    /// # Errors
    /// Code 3 for a null value or a real that is not strictly positive.
    pub fn set_element_size(&mut self, size: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(size) = size else {
            return Err(FeatureError::NullArgument("elementSize"));
        };
        if let Some(value) = size.as_real()
            && value <= 0.0
        {
            return Err(FeatureError::InvalidArgument("elementSize"));
        }
        self.element_size = Some(size);
        Ok(())
    }

    /// `meshingApproach` (get, §19.3): the meshing approach; **Advanced** by
    /// default.
    #[must_use]
    pub const fn meshing_approach(&self) -> VolumetricMeshingApproachTypes {
        self.meshing_approach
    }

    /// `meshingApproach` (set, §19.3): the raw API value; any value outside
    /// 0..=1 fails with code **2** (the §19 explicit override).
    ///
    /// # Errors
    /// Code 2 for an out-of-range value.
    pub fn set_meshing_approach(&mut self, value: i32) -> Result<(), FeatureError> {
        self.meshing_approach = VolumetricMeshingApproachTypes::from_api_value(value)?;
        Ok(())
    }

    /// `isVolumetricModelRemoved` (get, §19.3): **true** by default
    /// (confirmed).
    #[must_use]
    pub const fn is_volumetric_model_removed(&self) -> bool {
        self.is_volumetric_model_removed
    }

    /// `isVolumetricModelRemoved` (set, §19.3): no range check.
    pub const fn set_is_volumetric_model_removed(&mut self, removed: bool) {
        self.is_volumetric_model_removed = removed;
    }

    /// `isSmallShellsRemoved` (get, §19.3): **false** by default
    /// (confirmed; the earlier notes that said true are superseded by
    /// §19).
    #[must_use]
    pub const fn is_small_shells_removed(&self) -> bool {
        self.is_small_shells_removed
    }

    /// `isSmallShellsRemoved` (set, §19.3): no range check.
    pub const fn set_is_small_shells_removed(&mut self, removed: bool) {
        self.is_small_shells_removed = removed;
    }

    /// `smallShellThreshold` (get, §19.3): the stored ValueInput (unitless
    /// fraction of the total mesh area); **0.02** by default (confirmed).
    #[must_use]
    pub const fn small_shell_threshold(&self) -> &ValueInput {
        &self.small_shell_threshold
    }

    /// `smallShellThreshold` (set, §19.3): accepts only
    /// 0 < value < 1 — 0, 1, negatives and null fail with code 3. The range
    /// check runs on real values only — an expression cannot be evaluated at
    /// this layer (CF-208); at creation the evaluated value is re-checked
    /// against the closed range [0, 1] when isSmallShellsRemoved is true
    /// (see [`add_volumetric_model_to_mesh`]).
    ///
    /// # Errors
    /// Code 3 for a null value or a real outside the open range (0, 1).
    pub fn set_small_shell_threshold(
        &mut self,
        threshold: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(threshold) = threshold else {
            return Err(FeatureError::NullArgument("smallShellThreshold"));
        };
        if let Some(value) = threshold.as_real()
            && (value <= 0.0 || value >= 1.0)
        {
            return Err(FeatureError::InvalidArgument("smallShellThreshold"));
        }
        self.small_shell_threshold = threshold;
        Ok(())
    }

    /// `isComputeSuspended` (get, §19.3): **false** by default. True: when an
    /// entity the feature depends on changes, the feature is not recomputed
    /// automatically and must be recomputed by hand.
    #[must_use]
    pub const fn is_compute_suspended(&self) -> bool {
        self.is_compute_suspended
    }

    /// `isComputeSuspended` (set, §19.3): no range check.
    pub const fn set_is_compute_suspended(&mut self, suspended: bool) {
        self.is_compute_suspended = suspended;
    }
}

// ---------------------------------------------------------------------------
// The stored states (§6.3 state pattern: parametric designs only)
// ---------------------------------------------------------------------------

/// The stored state of a parametric volumetric model feature (M-Z §19.1).
/// Direct features carry no state (§6.3): their state readbacks return null.
///
/// The feature owns a `VolumetricModel` created at compute time; the model
/// handle is unsettled at this layer (CF-204/CF-205), so the state carries only
/// the boundary body.
#[derive(Clone, Debug)]
pub struct VolumetricModelState {
    boundary_body: VolumetricBoundaryBody,
}

impl VolumetricModelState {
    pub(crate) fn new(input: &VolumetricModelFeatureInput) -> Self {
        Self {
            // `add` rejects an unset boundary body before the state is built,
            // so the input always carries one here.
            boundary_body: *input
                .boundary_body()
                .expect("the add path rejects an unset boundary body"),
        }
    }

    /// The boundary body the feature attaches to (§19.1).
    #[must_use]
    pub const fn boundary_body(&self) -> &VolumetricBoundaryBody {
        &self.boundary_body
    }
}

/// The stored state of a parametric volumetric custom feature (M-Z §19.2).
/// Direct features carry no state (§6.3) — and custom features exist only in
/// parametric designs (§19: the direct-mode rejection at `add`).
#[derive(Clone, Debug)]
pub struct VolumetricCustomState {
    boundary_body: VolumetricBoundaryBody,
    volumetric_model: Option<u64>,
    /// The role parameters allocated at `add` (none: §21.4 registers no
    /// parameter field on the persisted custom model). Kept for the house shape.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl VolumetricCustomState {
    pub(crate) fn new(input: &VolumetricCustomFeatureInput) -> Self {
        Self {
            // `add` rejects an unset boundary body before the state is built,
            // so the input always carries one here.
            boundary_body: *input
                .boundary_body()
                .expect("the add path rejects an unset boundary body"),
            volumetric_model: input.volumetric_model,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The boundary body the feature attaches to (§19.2).
    #[must_use]
    pub const fn boundary_body(&self) -> &VolumetricBoundaryBody {
        &self.boundary_body
    }

    /// The volumetric model handle the input carried at creation (§19.2, raw
    /// `u64`, CF-165): null when the input entity was a boundary body.
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }
}

/// The stored state of a parametric to-mesh feature (M-Z §19.3). Direct
/// features carry no state (§6.3): their state readbacks return null.
///
/// The computed element size, the mesh body output and the resolution
/// reconstruction need the volume layer (CF-204/CF-205); the state carries the
/// requested configuration as the input gave it.
#[derive(Clone, Debug)]
pub struct VolumetricModelToMeshState {
    volumetric_model: Option<u64>,
    refinement_type: VolumetricMeshRefinementTypes,
    element_size: Option<ValueInput>,
    meshing_approach: VolumetricMeshingApproachTypes,
    is_volumetric_model_removed: bool,
    is_small_shells_removed: bool,
    small_shell_threshold: ValueInput,
    is_compute_suspended: bool,
    /// The role parameters allocated at `add` (the provisional roles, CF-202).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl VolumetricModelToMeshState {
    pub(crate) fn new(input: &VolumetricModelToMeshFeatureInput) -> Self {
        Self {
            volumetric_model: input.volumetric_model,
            refinement_type: input.refinement_type,
            element_size: input.element_size.clone(),
            meshing_approach: input.meshing_approach,
            is_volumetric_model_removed: input.is_volumetric_model_removed,
            is_small_shells_removed: input.is_small_shells_removed,
            small_shell_threshold: input.small_shell_threshold.clone(),
            is_compute_suspended: input.is_compute_suspended,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The volumetric model handle (§19.3, raw `u64`, CF-165).
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }

    /// Sets the volumetric model handle (the gated setter).
    pub(crate) fn set_volumetric_model(&mut self, model: u64) {
        self.volumetric_model = Some(model);
    }

    /// The refinement type (§19.3). The feature-side getter reconstructs the
    /// rounded resolution from the computed size (64→Low,
    /// 128→Medium, 256→High, else Custom); the reconstruction needs the worker
    /// and is not modelled (CF-204), so the stored type reads back as set.
    #[must_use]
    pub const fn refinement_type(&self) -> VolumetricMeshRefinementTypes {
        self.refinement_type
    }

    /// Sets the refinement type (the gated edit, which requires
    /// rollback).
    pub(crate) fn set_refinement_type(&mut self, refinement: VolumetricMeshRefinementTypes) {
        self.refinement_type = refinement;
    }

    /// The element size the input carried (§19.3): null while unset.
    #[must_use]
    pub const fn element_size(&self) -> Option<&ValueInput> {
        self.element_size.as_ref()
    }

    /// The meshing approach (§19.3).
    #[must_use]
    pub const fn meshing_approach(&self) -> VolumetricMeshingApproachTypes {
        self.meshing_approach
    }

    /// Sets the meshing approach.
    pub(crate) fn set_meshing_approach(&mut self, approach: VolumetricMeshingApproachTypes) {
        self.meshing_approach = approach;
    }

    /// The remove-model flag (§19.3).
    #[must_use]
    pub const fn is_volumetric_model_removed(&self) -> bool {
        self.is_volumetric_model_removed
    }

    /// Sets the remove-model flag.
    pub(crate) fn set_is_volumetric_model_removed(&mut self, removed: bool) {
        self.is_volumetric_model_removed = removed;
    }

    /// The small-shells-removed flag (§19.3).
    #[must_use]
    pub const fn is_small_shells_removed(&self) -> bool {
        self.is_small_shells_removed
    }

    /// Sets the small-shells-removed flag.
    pub(crate) fn set_is_small_shells_removed(&mut self, removed: bool) {
        self.is_small_shells_removed = removed;
    }

    /// The small-shell threshold (§19.3).
    #[must_use]
    pub const fn small_shell_threshold(&self) -> &ValueInput {
        &self.small_shell_threshold
    }

    /// The compute-suspension flag (§19.3).
    #[must_use]
    pub const fn is_compute_suspended(&self) -> bool {
        self.is_compute_suspended
    }

    /// Sets the compute-suspension flag.
    pub(crate) fn set_is_compute_suspended(&mut self, suspended: bool) {
        self.is_compute_suspended = suspended;
    }
}

// ---------------------------------------------------------------------------
// The collection views (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The `VolumetricModelFeatures` collection view (§19.1).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricModelFeatures<'a> {
    comp: &'a Component,
}

impl<'a> VolumetricModelFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The model features in creation order (§19.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::VolumetricModel)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§19.1): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<VolumetricModelFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(VolumetricModelFeature::new(self.comp, id))
    }

    /// `count` (§19.1): the live model features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§19.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricModelFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(VolumetricModelFeature::new(self.comp, id))
    }

    /// §19.1 `createInput(boundaryBody)`: the boundary body fills the input.
    /// The body must be a BRepBody or MeshBody in the same parent component as
    /// the collection — the add path resolves it through the component's asset
    /// tables (finding 4); the internal component/asset checks (code 2) stay
    /// unmodelled (CF-203).
    #[must_use]
    pub fn create_input(boundary_body: VolumetricBoundaryBody) -> VolumetricModelFeatureInput {
        let mut input = VolumetricModelFeatureInput::new();
        // The setter only rejects nulls; the body is non-null here.
        let _ = input.set_boundary_body(Some(boundary_body));
        input
    }

    /// §19.1 `createInput` from the raw API: a null boundary body fails with
    /// code **2** (the setter's confirmed override).
    ///
    /// # Errors
    /// Code 2 for a null boundary body.
    pub fn create_input_raw(
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<VolumetricModelFeatureInput, FeatureError> {
        let mut input = VolumetricModelFeatureInput::new();
        input.set_boundary_body(boundary_body)?;
        Ok(input)
    }
}

/// The `VolumetricCustomFeatures` collection view (§19.2).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricCustomFeatures<'a> {
    comp: &'a Component,
}

impl<'a> VolumetricCustomFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The custom features in creation order (§19.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::VolumetricCustom)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§19.2): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<VolumetricCustomFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(VolumetricCustomFeature::new(self.comp, id))
    }

    /// `count` (§19.2): the live custom features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§19.2): here the API takes an *internal* name. The
    /// model layer matches the timeline name like every other collection; the
    /// internal-name matching is not modelled (CF-206).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricCustomFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(VolumetricCustomFeature::new(self.comp, id))
    }

    /// §19.2 `createInput(entity)`: the constructor dispatches the
    /// entity by runtime type — a `VolumetricModel` goes to the
    /// `volumetricModel` setter, a boundary body to the `boundaryBody` setter.
    /// The entity must be a VolumetricModel, or a boundary body that already
    /// has a volumetric model — the model-graph check (code 2) is modelled at
    /// the add path; the internal component/body-entity checks stay unmodelled
    /// (CF-203).
    #[must_use]
    pub fn create_input(entity: VolumetricCustomEntity) -> VolumetricCustomFeatureInput {
        let mut input = VolumetricCustomFeatureInput::new();
        match entity {
            VolumetricCustomEntity::VolumetricModel(model) => {
                // The dispatch only fails on a null (impossible here) or a
                // setter failure; the model handle carries no check at this
                // layer.
                let _ = input.set_volumetric_model(Some(model));
            }
            VolumetricCustomEntity::BoundaryBody(boundary_body) => {
                let _ = input.set_boundary_body(Some(boundary_body));
            }
        }
        input
    }

    /// §19.2 `createInput` from the raw API: a null entity fails with code 3.
    /// A setter failure during construction raises code 2 so
    /// `createInput` returns null — except that a code-3 record the setter
    /// already made is kept (the §1.2 last-error rule); neither setter can fail
    /// on a non-null entity at this layer.
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn create_input_raw(
        entity: Option<VolumetricCustomEntity>,
    ) -> Result<VolumetricCustomFeatureInput, FeatureError> {
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("entity"));
        };
        Ok(VolumetricCustomFeatures::create_input(entity))
    }
}

/// The `VolumetricModelToMeshFeatures` collection view (§19.3).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricModelToMeshFeatures<'a> {
    comp: &'a Component,
}

impl<'a> VolumetricModelToMeshFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The to-mesh features in creation order (§19.3).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::VolumetricModelToMesh)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§19.3): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<VolumetricModelToMeshFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(VolumetricModelToMeshFeature::new(self.comp, id))
    }

    /// `count` (§19.3): the live to-mesh features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§19.3): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricModelToMeshFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(VolumetricModelToMeshFeature::new(self.comp, id))
    }

    /// §19.3 `createInput(volumetricModel)`: the model fills the input. The
    /// model must be in the same parent component as the collection — for the
    /// to-mesh feature that condition is only an internal sanity check
    /// (code 2, §19); the add path resolves it through the component's model
    /// table (finding 4).
    #[must_use]
    pub fn create_input(volumetric_model: u64) -> VolumetricModelToMeshFeatureInput {
        let mut input = VolumetricModelToMeshFeatureInput::new();
        // The setter only rejects nulls; the handle is non-null here.
        let _ = input.set_volumetric_model(Some(volumetric_model));
        input
    }

    /// §19.3 `createInput` from the raw API: a null model fails with code
    /// **2** (modelled reading, CF-208 — §19 lists no code for this path; the
    /// code follows the §19 `volumetricModel` convention, the feature-side
    /// setter uses code 2 for a null or wrongly typed value).
    ///
    /// # Errors
    /// Code 2 for a null model.
    pub fn create_input_raw(
        volumetric_model: Option<u64>,
    ) -> Result<VolumetricModelToMeshFeatureInput, FeatureError> {
        let mut input = VolumetricModelToMeshFeatureInput::new();
        input.set_volumetric_model(volumetric_model)?;
        Ok(input)
    }
}

// ---------------------------------------------------------------------------
// The add paths (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The to-mesh feature's provisional parameter roles (CF-202): §24.6 has no
/// volumetric row; the names follow the persisted to-mesh
/// fields `paramElementSize` and `paramSmallMeshThreshold` (§21.4), in that
/// source order. `paramResolution` is not allocated: it is not an API
/// `ModelParameter` (§19.3 lists only `elementSize` and `smallShellThreshold`).
pub(crate) const VOLUMETRIC_TO_MESH_ROLES: &[&str] =
    &["paramElementSize", "paramSmallMeshThreshold"];

/// `VolumetricModelFeatures.add(input)` (§19.1): creates the volumetric model
/// feature.
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_model(
    comp: &mut Component,
    input: &VolumetricModelFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_volumetric_model(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The model-feature creation helper (called from the
/// collection's `add`): the settled order is the boundary body never set (3),
/// then the same-component resolution (an unregistered or foreign body fails
/// with code 3 — the internal component/asset checks (2) stay unmodelled, CF-203),
/// then the body already has a volumetric model (3). The license branch is
/// excluded (GOALS.md).
fn create_volumetric_model(
    comp: &mut Component,
    input: &VolumetricModelFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let Some(boundary_body) = input.boundary_body() else {
        return Err(FeatureError::RequestFailed(
            "the boundary body was never set",
        ));
    };
    // The same-component condition (§19.1): the boundary body must lie in the
    // collection's component — registered in its asset tables and present in
    // the current timeline state (a body an active Remove has removed is
    // absent, §3.5). An unregistered, foreign, deleted or removed body fails
    // with the settled code 3.
    if !body_resolves(comp, *boundary_body) {
        return Err(FeatureError::RequestFailed(
            "the boundary body lies outside the collection's component",
        ));
    }
    // The body already has a volumetric model (3): the settled check reads the
    // existing model features' states.
    for feature in comp.iter_creation_order() {
        if feature.class() != FeatureClass::VolumetricModel {
            continue;
        }
        let Some(state) = comp.volumetric_model_state(feature.id()) else {
            continue; // a direct feature has no state; the check cannot run on it
        };
        if state.boundary_body() == boundary_body {
            return Err(FeatureError::RequestFailed(
                "the boundary body already has a volumetric model",
            ));
        }
    }

    // The request executes. Volumetric model features have no roles (§21.4:
    // the persisted volumetric model registers no parameter field). §19 records
    // no direct-design rejection for this family (unlike custom), so the
    // house dual path applies: a direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::VolumetricModel, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::VolumetricModel, &[])
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null.
    if comp.is_parametric_component() {
        comp.set_volumetric_model_state(id, VolumetricModelState::new(input));
    }

    Ok(id)
}

/// `VolumetricCustomFeatures.add(input)` (§19.2): creates the volumetric
/// custom feature. Custom volumetric features exist only in parametric designs
/// (§19: the direct-mode rejection).
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_custom(
    comp: &mut Component,
    input: &VolumetricCustomFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_volumetric_custom(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The custom-feature creation helper: the
/// settled order is the boundary body never set (3), then the direct-modeling
/// mode (3), then the model-graph check (2: the body must already have a
/// volumetric model — the modelled reading scans the model features' states
/// for it, CF-203), then the boundary body already carries a custom volumetric
/// feature (3 — at most one custom per body). The internal component/body-
/// entity and asset/worker checks (2) are not modelled (CF-203).
fn create_volumetric_custom(
    comp: &mut Component,
    input: &VolumetricCustomFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let Some(boundary_body) = input.boundary_body() else {
        return Err(FeatureError::RequestFailed(
            "the boundary body was never set",
        ));
    };
    // The design is in direct-modeling mode (3): custom volumetric features
    // exist only in parametric designs (§19).
    if !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "custom volumetric features exist only in parametric designs",
        ));
    }
    // The model-graph check (§19.2: the body must already have a volumetric
    // model). The modelled reading scans the component's volumetric model
    // states for the body; no match fails with the internal-validation code 2
    // (finding 4, decision B).
    let has_model = comp
        .iter_creation_order()
        .filter(|f| f.class() == FeatureClass::VolumetricModel)
        .filter_map(|f| comp.volumetric_model_state(f.id()))
        .any(|state| state.boundary_body() == boundary_body);
    if !has_model {
        return Err(FeatureError::InternalValidation(
            "the boundary body has no volumetric model",
        ));
    }
    // The boundary body already carries a custom volumetric feature (3): the
    // settled check reads the existing custom features' states.
    for feature in comp.iter_creation_order() {
        if feature.class() != FeatureClass::VolumetricCustom {
            continue;
        }
        let Some(state) = comp.volumetric_custom_state(feature.id()) else {
            continue;
        };
        if state.boundary_body() == boundary_body {
            return Err(FeatureError::RequestFailed(
                "the boundary body already carries a custom volumetric feature",
            ));
        }
    }

    // The request executes: parametric only (the gate above), and no roles
    // (§21.4: the persisted custom model registers no parameter field).
    let id = comp.add_feature_with_roles(FeatureClass::VolumetricCustom, &[]);

    let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
        Some(f) => f.parameters().to_vec(),
        None => {
            return Err(FeatureError::InternalValidation(
                "the fresh custom feature is not live",
            ));
        }
    };
    let mut state = VolumetricCustomState::new(input);
    state.set_param_ids(param_ids);
    comp.set_volumetric_custom_state(id, state);

    Ok(id)
}

/// `VolumetricModelToMeshFeatures.add(input)` (§19.3): creates the to-mesh
/// feature.
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_model_to_mesh(
    comp: &mut Component,
    input: &VolumetricModelToMeshFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_volumetric_model_to_mesh(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The to-mesh creation helper (called by the collection's
/// `add`): the settled order resolves the input model first (§19.3's
/// same-component condition is "only an internal sanity check (code 2)" — an
/// unresolvable or foreign model fails with the internal-validation code; an
/// unset model stays accepted, not spec-settled), then the small-shell
/// threshold re-check — the evaluated value is checked against the closed
/// range [0, 1] only when isSmallShellsRemoved is true (an expression that
/// evaluates to exactly 0 or 1 passes there; expressions cannot be evaluated
/// at this layer, CF-208) — and the request execution. The preset resolution
/// computation (High=256, Medium=128, Low=64; Custom 1024 or the clamped
/// `sideResolutionForElementSize`) and the "computed element size must be > 0"
/// internal validation (code 2) need the model's bounding box and are not
/// modelled (CF-204).
fn create_volumetric_model_to_mesh(
    comp: &mut Component,
    input: &VolumetricModelToMeshFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The same-component resolution runs first (§19.3: the model must lie in
    // the collection's component — "only an internal sanity check (code 2)").
    // An unset model stays accepted here: the spec does not settle a rejection
    // for the never-set form.
    if let Some(model) = input.volumetric_model()
        && !comp.owns_volumetric_model(model)
    {
        return Err(FeatureError::InternalValidation(
            "the volumetric model lies outside the collection's component",
        ));
    }

    // The creation-time threshold re-check (§19.3): the closed
    // range [0, 1], only when isSmallShellsRemoved is true. The failure code is
    // a modelled reading (3, CF-208): the value is user-supplied, matching the
    // setter's code-3 rejections.
    if input.is_small_shells_removed()
        && let Some(value) = input.small_shell_threshold().as_real()
        && !(0.0..=1.0).contains(&value)
    {
        return Err(FeatureError::InvalidArgument("smallShellThreshold"));
    }

    // The request executes: the two provisional role parameters are allocated
    // in the fixed source order (CF-202). §19 records no direct-design
    // rejection for this family, so the house dual path applies (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(
            FeatureClass::VolumetricModelToMesh,
            VOLUMETRIC_TO_MESH_ROLES,
        )
    } else {
        comp.add_feature_without_timeline(
            FeatureClass::VolumetricModelToMesh,
            VOLUMETRIC_TO_MESH_ROLES,
        )
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The role parameters exist on both design kinds (the shared
    // add body allocates them).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh to-mesh feature is not live",
                ));
            }
        };
        let mut state = VolumetricModelToMeshState::new(input);
        state.set_param_ids(param_ids);
        comp.set_volumetric_model_to_mesh_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature views (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The `VolumetricModelFeature` readback surface (§19.1).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricModelFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> VolumetricModelFeature<'a> {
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

    fn state(&self) -> Option<&'a VolumetricModelState> {
        self.comp.volumetric_model_state(self.feature)
    }

    /// `volumetricModel` (§19.1, RO): the feature's volumetric model
    /// (a volumetric model handle, typed as a plain base object in the API
    /// surface). The model is created at compute time; the handle is unsettled
    /// at this layer and the readback returns null until the compute wiring
    /// (item 9) supplies it (CF-204/CF-205).
    #[must_use]
    pub fn volumetric_model(&self) -> Option<u64> {
        None
    }

    /// The stored boundary body (§19.1): null for a direct feature (§6.3).
    #[must_use]
    pub fn boundary_body(&self) -> Option<&'a VolumetricBoundaryBody> {
        self.state().map(VolumetricModelState::boundary_body)
    }
}

/// The `VolumetricCustomFeature` readback surface (§19.2).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricCustomFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> VolumetricCustomFeature<'a> {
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

    fn state(&self) -> Option<&'a VolumetricCustomState> {
        self.comp.volumetric_custom_state(self.feature)
    }

    /// `volumetricModel` (§19.2, RO): the feature's volumetric model (raw
    /// handle, CF-165). Null for a direct feature (§6.3) and unsettled at this
    /// layer until the compute wiring supplies the model handle (CF-204/CF-205).
    #[must_use]
    pub fn volumetric_model(&self) -> Option<u64> {
        None
    }

    /// The stored boundary body (§19.2): null for a direct feature (§6.3) —
    /// and custom features have no direct form anyway (§19).
    #[must_use]
    pub fn boundary_body(&self) -> Option<&'a VolumetricBoundaryBody> {
        self.state().map(VolumetricCustomState::boundary_body)
    }

    /// The volumetric model handle the input carried at creation (§19.2): null
    /// for a direct feature (§6.3).
    #[must_use]
    pub fn creation_volumetric_model(&self) -> Option<Option<u64>> {
        self.state().map(VolumetricCustomState::volumetric_model)
    }
}

/// The `VolumetricModelToMeshFeature` readback surface (§19.3).
#[derive(Clone, Copy, Debug)]
pub struct VolumetricModelToMeshFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> VolumetricModelToMeshFeature<'a> {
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

    fn state(&self) -> Option<&'a VolumetricModelToMeshState> {
        self.comp.volumetric_model_to_mesh_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// to-mesh role parameters resolve on **both design kinds** (the shared add
    /// body allocates them; CF-202).
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `volumetricModel` (§19.3, RW): the stored model handle (raw `u64`,
    /// CF-165); null for a direct feature (§6.3).
    #[must_use]
    pub fn volumetric_model(&self) -> Option<Option<u64>> {
        self.state()
            .map(VolumetricModelToMeshState::volumetric_model)
    }

    /// `refinementType` (§19.3, RW): null for a direct feature (§6.3). The real
    /// getter reconstructs the rounded resolution from the
    /// computed size (64→Low, 128→Medium, 256→High, else Custom — the enum need
    /// not round-trip) and fails with code 2 for a missing worker or code 3 for
    /// a missing model before conversion; the reconstruction is not modelled
    /// (CF-204), so the stored type reads back as set.
    #[must_use]
    pub fn refinement_type(&self) -> Option<VolumetricMeshRefinementTypes> {
        self.state()
            .map(VolumetricModelToMeshState::refinement_type)
    }

    /// `meshingApproach` (§19.3, RW): null for a direct feature (§6.3).
    #[must_use]
    pub fn meshing_approach(&self) -> Option<VolumetricMeshingApproachTypes> {
        self.state()
            .map(VolumetricModelToMeshState::meshing_approach)
    }

    /// `isVolumetricModelRemoved` (§19.3, RW): null for a direct feature
    /// (§6.3).
    #[must_use]
    pub fn is_volumetric_model_removed(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_volumetric_model_removed)
    }

    /// `isSmallShellsRemoved` (§19.3, RW): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_small_shells_removed(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_small_shells_removed)
    }

    /// `isComputeSuspended` (§19.3, RW): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_compute_suspended(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_compute_suspended)
    }

    /// `elementSize` (§19.3, RO): the feature's element-size `ModelParameter`
    /// (the provisional `paramElementSize` role — CF-202). Read-only (§25);
    /// the header says changing its value needs the roll-back marker just before
    /// the feature (§1.6 exception, line 157) — that gate is not modelled on the
    /// shared parameter edit (CF-207). Resolves on **both design kinds** (the
    /// shared add body allocates the role).
    #[must_use]
    pub fn element_size(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("paramElementSize")
    }

    /// `smallShellThreshold` (§19.3, RO): the feature's small-shell-threshold
    /// `ModelParameter` (the provisional `paramSmallMeshThreshold` role —
    /// CF-202). Same shape as `elementSize` (CF-207).
    #[must_use]
    pub fn small_shell_threshold(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("paramSmallMeshThreshold")
    }

    /// `meshBody` (§19.3, RO): the mesh body the feature outputs. Unsettled at
    /// this layer until the compute wiring (item 9) runs the to-mesh
    /// worker: the readback returns null (CF-205).
    #[must_use]
    pub fn mesh_body(&self) -> Option<u64> {
        None
    }

    // -----------------------------------------------------------------------
    // The gated setters (§19.3): associated functions over the component, the
    // house pattern for feature-side mutators (the web §20 precedent). §19.3
    // settles the six RW members as "need rollTo"; the argument checks run
    // before the gate (§1.6 precedent; the setter's order is settled: the
    // null/type check records code 2 before the gate's code 3). Finding 12:
    // the feature existence and class are validated before the mutation too —
    // a missing handle fails the shared gate (RollBackState::Missing, code 3)
    // and a handle of another class fails require_to_mesh_feature (code 3),
    // so no setter reports success without updating anything.
    // -----------------------------------------------------------------------

    /// Finding 12: the §19.3 setters mutate only a to-mesh feature. A handle
    /// that names another feature fails the mutation with code 3 instead of
    /// the state lookup reading null and the setter reporting success without
    /// updating anything.
    fn require_to_mesh_feature(comp: &Component, feature: FeatureId) -> Result<(), FeatureError> {
        if comp
            .feature(feature)
            .is_some_and(|f| f.class() == FeatureClass::VolumetricModelToMesh)
        {
            Ok(())
        } else {
            Err(FeatureError::InvalidArgument("feature"))
        }
    }

    /// `volumetricModel` (set, §19.3 RW): a null or wrongly
    /// typed value fails with code **2** first; then the roll-back gate (code
    /// 3 when not editable); then the model resolution — an unresolvable or
    /// foreign model fails with code **2** (§19.3: the model must lie in the
    /// collection's component, "only an internal sanity check"); then the
    /// store. The worker check (code 2) is not modelled (CF-203).
    ///
    /// # Errors
    /// Code 2 for a null model, then code 3 for a feature that cannot be edited
    /// (§1.6), then code 2 for a model outside the collection's component.
    pub fn set_volumetric_model(
        comp: &mut Component,
        feature: FeatureId,
        model: Option<u64>,
    ) -> Result<(), FeatureError> {
        let Some(model) = model else {
            return Err(FeatureError::InternalValidation("volumetricModel"));
        };
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if !comp.owns_volumetric_model(model) {
            return Err(FeatureError::InternalValidation(
                "the volumetric model lies outside the collection's component",
            ));
        }
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_volumetric_model(model);
        }
        Ok(())
    }

    /// `refinementType` (set, §19.3 RW): an out-of-range value
    /// fails with code **2** first (the §19 override); then the roll-back gate
    /// (code 3 — "an edit of `refinementType` requires rollback"); then the
    /// store. The real edit runs the method-1 converter with 256, 128 or 64,
    /// and Custom takes the current positive worker element size as the
    /// resolution argument (no fallback or clamp); that computation is not
    /// modelled (CF-204).
    ///
    /// # Errors
    /// Code 2 for an out-of-range value, then code 3 for a feature that cannot
    /// be edited (§1.6).
    pub fn set_refinement_type(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let refinement = VolumetricMeshRefinementTypes::from_api_value(value)?;
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_refinement_type(refinement);
        }
        Ok(())
    }

    /// `meshingApproach` (set, §19.3 RW): an out-of-range value fails with code
    /// **2** first (the §19 override); then the roll-back gate (code 3); then
    /// the store.
    ///
    /// # Errors
    /// Code 2 for an out-of-range value, then code 3 for a feature that cannot
    /// be edited (§1.6).
    pub fn set_meshing_approach(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let approach = VolumetricMeshingApproachTypes::from_api_value(value)?;
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_meshing_approach(approach);
        }
        Ok(())
    }

    /// `isVolumetricModelRemoved` (set, §19.3 RW): the roll-back gate (code 3
    /// when not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_volumetric_model_removed(
        comp: &mut Component,
        feature: FeatureId,
        removed: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_is_volumetric_model_removed(removed);
        }
        Ok(())
    }

    /// `isSmallShellsRemoved` (set, §19.3 RW): the roll-back gate (code 3 when
    /// not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_small_shells_removed(
        comp: &mut Component,
        feature: FeatureId,
        removed: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_is_small_shells_removed(removed);
        }
        Ok(())
    }

    /// `isComputeSuspended` (set, §19.3 RW): the roll-back gate (code 3 when
    /// not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_compute_suspended(
        comp: &mut Component,
        feature: FeatureId,
        suspended: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            s.set_is_compute_suspended(suspended);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

    use super::*;
    use crate::error::FeatureErrorCode;

    fn body(n: u32) -> VolumetricBoundaryBody {
        VolumetricBoundaryBody::BRepBody(BodyId::new(n))
    }

    // Fresh registered bodies and models come from the counter range; the
    // negative-path range never registers, so a negative test cannot hit a
    // handle some other component of the same test registered.
    fn fresh_body(owner: &mut Component) -> VolumetricBoundaryBody {
        static NEXT: AtomicU32 = AtomicU32::new(1_000_000);
        let body =
            VolumetricBoundaryBody::BRepBody(BodyId::new(NEXT.fetch_add(1, Ordering::Relaxed)));
        record_boundary_body(owner, body);
        body
    }

    fn fresh_model(owner: &mut Component) -> u64 {
        static NEXT: AtomicU64 = AtomicU64::new(1_000_000);
        let model = NEXT.fetch_add(1, Ordering::Relaxed);
        record_volumetric_model(owner, model);
        model
    }

    /// A body in the reserved range: never registered (the negative paths).
    fn unregistered_body() -> VolumetricBoundaryBody {
        static NEXT: AtomicU32 = AtomicU32::new(900_000);
        VolumetricBoundaryBody::BRepBody(BodyId::new(NEXT.fetch_add(1, Ordering::Relaxed)))
    }

    /// An unregistered model handle (the reserved range).
    fn unregistered_model() -> u64 {
        static NEXT: AtomicU64 = AtomicU64::new(900_000);
        NEXT.fetch_add(1, Ordering::Relaxed)
    }

    #[test]
    fn class_count_is_53() {
        assert_eq!(FeatureClass::COUNT, 53);
    }

    #[test]
    fn enum_values_and_ranges() {
        assert_eq!(VolumetricMeshRefinementTypes::High.api_value(), 0);
        assert_eq!(VolumetricMeshRefinementTypes::Medium.api_value(), 1);
        assert_eq!(VolumetricMeshRefinementTypes::Low.api_value(), 2);
        assert_eq!(VolumetricMeshRefinementTypes::Custom.api_value(), 3);
        assert_eq!(VolumetricMeshingApproachTypes::Advanced.api_value(), 0);
        assert_eq!(VolumetricMeshingApproachTypes::Original.api_value(), 1);

        // Both enum setters fail out of range with code 2 — the §19 explicit
        // override of the §24.7 general rule.
        let mut input = VolumetricModelToMeshFeatureInput::new();
        let err = input.set_refinement_type(4).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(matches!(err, FeatureError::InternalValidation(_)));
        let err = input.set_meshing_approach(2).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        input.set_refinement_type(3).unwrap();
        assert_eq!(
            input.refinement_type(),
            VolumetricMeshRefinementTypes::Custom
        );
        input.set_meshing_approach(1).unwrap();
        assert_eq!(
            input.meshing_approach(),
            VolumetricMeshingApproachTypes::Original
        );
    }

    #[test]
    fn to_mesh_input_defaults_are_code_confirmed() {
        let input = VolumetricModelToMeshFeatureInput::new();
        assert_eq!(input.refinement_type(), VolumetricMeshRefinementTypes::Low);
        assert_eq!(
            input.meshing_approach(),
            VolumetricMeshingApproachTypes::Advanced
        );
        assert!(input.is_volumetric_model_removed());
        assert!(!input.is_small_shells_removed());
        assert!(!input.is_compute_suspended());
        assert!(input.element_size().is_none());
        assert_eq!(input.small_shell_threshold(), &ValueInput::Real(0.02));
        assert!(input.volumetric_model().is_none());
    }

    #[test]
    fn boundary_body_setter_null_is_code_2() {
        let mut input = VolumetricModelFeatureInput::new();
        let err = input.set_boundary_body(None).unwrap_err();
        // The confirmed override: null is code 2, not the §24.7 code 3.
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        input.set_boundary_body(Some(body(1))).unwrap();
        assert_eq!(input.boundary_body(), Some(&body(1)));
    }

    #[test]
    fn model_create_input_null_is_code_2() {
        let err = VolumetricModelFeatures::create_input_raw(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        let input = VolumetricModelFeatures::create_input_raw(Some(body(7))).unwrap();
        assert_eq!(input.boundary_body(), Some(&body(7)));
    }

    #[test]
    fn custom_create_input_dispatches_by_entity_kind() {
        let err = VolumetricCustomFeatures::create_input_raw(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("entity")));

        // A VolumetricModel entity goes to the volumetricModel setter.
        let input =
            VolumetricCustomFeatures::create_input(VolumetricCustomEntity::VolumetricModel(42));
        assert_eq!(input.volumetric_model(), Some(42));
        assert!(input.boundary_body().is_none());

        // A boundary-body entity goes to the boundaryBody setter.
        let input =
            VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(body(9)));
        assert_eq!(input.boundary_body(), Some(&body(9)));
        assert!(input.volumetric_model().is_none());

        // The input-side setters reject nulls with code 2 (CF-208).
        let mut input = VolumetricCustomFeatureInput::new();
        assert_eq!(
            input.set_volumetric_model(None).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            input.set_boundary_body(None).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn to_mesh_input_setter_ranges() {
        let mut input = VolumetricModelToMeshFeatureInput::new();
        // elementSize: null code 3; a real that is not strictly > 0 code 3.
        assert_eq!(
            input.set_element_size(None).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(matches!(
            input.set_element_size(Some(ValueInput::Real(0.0))),
            Err(FeatureError::InvalidArgument("elementSize"))
        ));
        assert!(matches!(
            input.set_element_size(Some(ValueInput::Real(-1.0))),
            Err(FeatureError::InvalidArgument("elementSize"))
        ));
        input.set_element_size(Some(ValueInput::Real(0.5))).unwrap();
        assert_eq!(input.element_size(), Some(&ValueInput::Real(0.5)));

        // smallShellThreshold: null code 3; only 0 < value < 1.
        assert_eq!(
            input.set_small_shell_threshold(None).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        for value in [0.0, 1.0, -0.5] {
            assert!(matches!(
                input.set_small_shell_threshold(Some(ValueInput::Real(value))),
                Err(FeatureError::InvalidArgument("smallShellThreshold"))
            ));
        }
        input
            .set_small_shell_threshold(Some(ValueInput::Real(0.25)))
            .unwrap();
        assert_eq!(input.small_shell_threshold(), &ValueInput::Real(0.25));

        // The input-side volumetricModel setter rejects nulls with code 2
        // (CF-208).
        assert_eq!(
            input.set_volumetric_model(None).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        input.set_volumetric_model(Some(7)).unwrap();
        assert_eq!(input.volumetric_model(), Some(7));
    }

    #[test]
    fn add_model_feature_needs_a_boundary_body() {
        let mut comp = Component::new();
        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatureInput::new()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailed(_)));

        let boundary = fresh_body(&mut comp);
        let input = VolumetricModelFeatures::create_input(boundary);
        let id = add_volumetric_model(&mut comp, &input).unwrap();
        assert!(comp.feature(id).is_some());
        let view = VolumetricModelFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.boundary_body(), Some(&boundary));
        assert_eq!(view.volumetric_model(), None); // unsettled until compute (CF-205)
        assert_eq!(VolumetricModelFeatures::new(&comp).count(), 1);
    }

    #[test]
    fn model_add_rejects_unregistered_and_foreign_bodies() {
        // An unregistered handle: the settled same-component rejection (code
        // 3, finding 4).
        let mut comp = Component::new();
        let err = add_volumetric_model(
            &mut comp,
            &VolumetricModelFeatures::create_input(unregistered_body()),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailed(_)));

        // A foreign handle: registered to another component.
        let mut other = Component::new();
        let foreign = fresh_body(&mut other);
        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(foreign))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The same handle succeeds on its owning component.
        add_volumetric_model(&mut other, &VolumetricModelFeatures::create_input(foreign)).unwrap();
    }

    #[test]
    fn two_components_registering_the_same_raw_handle_do_not_overwrite_ownership() {
        // Finding 4: `BodyId` is an index within a topology, and two topologies
        // can each allocate body 0. Each component holds its own asset table,
        // so the second registration does not overwrite the first: both
        // components' own body 0 resolves, and a component that never
        // registered the handle stays foreign.
        let mut comp_a = Component::new();
        let mut comp_b = Component::new();
        let mut comp_c = Component::new();
        let body0 = VolumetricBoundaryBody::BRepBody(BodyId::new(0));
        record_boundary_body(&mut comp_a, body0);
        record_boundary_body(&mut comp_b, body0);

        // Each component's own body 0 resolves (under a shared unqualified key,
        // comp_b's registration overwrote comp_a's and comp_a's valid body
        // failed the same-component check).
        add_volumetric_model(&mut comp_a, &VolumetricModelFeatures::create_input(body0)).unwrap();
        add_volumetric_model(&mut comp_b, &VolumetricModelFeatures::create_input(body0)).unwrap();

        // The third component never registered the handle: code 3.
        let err = add_volumetric_model(&mut comp_c, &VolumetricModelFeatures::create_input(body0))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailed(_)));
    }

    #[test]
    fn a_body_gets_at_most_one_volumetric_model() {
        let mut comp = Component::new();
        let first = fresh_body(&mut comp);
        let second = fresh_body(&mut comp);
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(first)).unwrap();
        // The same boundary body: the settled "already has a volumetric model"
        // rejection (code 3).
        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(first))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A different body succeeds.
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(second)).unwrap();
        assert_eq!(VolumetricModelFeatures::new(&comp).count(), 2);
    }

    #[test]
    fn add_custom_feature_is_parametric_only() {
        // Direct design: the settled direct-mode rejection (code 3).
        let mut comp = Component::new_direct();
        let err = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(body(1))),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Parametric: an unset boundary body fails first (code 3).
        let mut comp = Component::new();
        let err =
            add_volumetric_custom(&mut comp, &VolumetricCustomFeatureInput::new()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Happy path: the body must already have a volumetric model (the
        // model-graph check, code 2) — add the model first.
        let boundary = fresh_body(&mut comp);
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(boundary)).unwrap();
        let id = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(boundary)),
        )
        .unwrap();
        let view = VolumetricCustomFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.boundary_body(), Some(&boundary));
        assert_eq!(view.id(), id);
    }

    #[test]
    fn a_body_gets_at_most_one_custom_feature() {
        let mut comp = Component::new();
        // Each body needs a volumetric model first (the model-graph check).
        let first = fresh_body(&mut comp);
        let second = fresh_body(&mut comp);
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(first)).unwrap();
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(second)).unwrap();
        add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(first)),
        )
        .unwrap();
        // The settled one-custom-per-body rejection (code 3).
        let err = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(first)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A different body succeeds.
        add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(second)),
        )
        .unwrap();
        assert_eq!(VolumetricCustomFeatures::new(&comp).count(), 2);
    }

    #[test]
    fn custom_add_requires_a_volumetric_model_on_the_body() {
        // The model-graph check (code 2, finding 4): a registered body without
        // a volumetric model fails the internal validation.
        let mut comp = Component::new();
        let bare = fresh_body(&mut comp);
        let err = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(bare)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(matches!(err, FeatureError::InternalValidation(_)));

        // The model entity form: the input carries no boundary body, so the
        // never-set rejection (code 3) runs first.
        let err = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::VolumetricModel(1)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailed(_)));
    }

    #[test]
    fn custom_item_by_name_matches_the_stored_timeline_name() {
        // The custom collection matches the stored timeline name like every
        // other collection (the modelled reading); the internal-name FORM
        // stays an open question (CF-206).
        let mut comp = Component::new();
        let boundary = fresh_body(&mut comp);
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(boundary)).unwrap();
        let id = add_volumetric_custom(
            &mut comp,
            &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(boundary)),
        )
        .unwrap();
        assert_eq!(
            comp.feature(id).unwrap().name(),
            "Custom Volumetric Model Feature1"
        );
        let views = VolumetricCustomFeatures::new(&comp);
        assert!(
            views
                .item_by_name("Custom Volumetric Model Feature1")
                .is_some()
        );
        // Case-sensitive, exact match only (§24.7).
        assert!(views.item_by_name("volumetric custom1").is_none());
        assert!(views.item_by_name("nope").is_none());
    }

    #[test]
    fn add_to_mesh_feature_rechecks_the_threshold_when_small_shells_removed() {
        // isSmallShellsRemoved false (the default): the creation re-check does
        // not run — an expression the layer cannot evaluate passes through
        // (CF-208), so a "2" expression is accepted at creation.
        let mut comp = Component::new();
        let mut input = VolumetricModelToMeshFeatures::create_input(fresh_model(&mut comp));
        input
            .set_small_shell_threshold(Some(ValueInput::Expression("2".to_owned())))
            .unwrap();
        add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
        assert_eq!(VolumetricModelToMeshFeatures::new(&comp).count(), 1);

        // isSmallShellsRemoved true: the closed range [0, 1] re-check runs on
        // real values. The setter's open range (0, 1) blocks
        // the out-of-range reals, so the tests set the field directly.
        let mut comp2 = Component::new();
        let mut input2 = VolumetricModelToMeshFeatures::create_input(fresh_model(&mut comp2));
        input2.set_is_small_shells_removed(true);
        input2.small_shell_threshold = ValueInput::Real(1.5);
        let err = add_volumetric_model_to_mesh(&mut comp2, &input2).unwrap_err();
        // The failure code is a modelled reading (3, CF-208): the value is
        // user-supplied, matching the setter's code-3 rejections.
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(
            err,
            FeatureError::InvalidArgument("smallShellThreshold")
        ));

        // The closed-range edges pass the re-check (§19.3: an expression that
        // evaluates to exactly 0 or 1 passes there) — 1.0 is inside [0, 1].
        let mut comp3 = Component::new();
        let mut input3 = VolumetricModelToMeshFeatures::create_input(fresh_model(&mut comp3));
        input3.set_is_small_shells_removed(true);
        input3.small_shell_threshold = ValueInput::Real(1.0);
        add_volumetric_model_to_mesh(&mut comp3, &input3).unwrap();
        let view = VolumetricModelToMeshFeatures::new(&comp3).item(0).unwrap();
        assert_eq!(view.is_small_shells_removed(), Some(true));
    }

    #[test]
    fn to_mesh_add_rejects_unregistered_and_foreign_models() {
        // An unregistered model: the §19 same-component condition is "only an
        // internal sanity check (code 2)" (finding 4).
        let mut comp = Component::new();
        let err = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(unregistered_model()),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(matches!(err, FeatureError::InternalValidation(_)));

        // A foreign model: registered to another component.
        let mut other = Component::new();
        let foreign = fresh_model(&mut other);
        let err = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(foreign),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        // The same handle succeeds on its owning component.
        add_volumetric_model_to_mesh(
            &mut other,
            &VolumetricModelToMeshFeatures::create_input(foreign),
        )
        .unwrap();
    }

    #[test]
    fn two_components_registering_the_same_raw_model_do_not_overwrite_ownership() {
        // Finding 4 (the model side): two components registering the same raw
        // model handle keep distinct arena-qualified entries, so neither
        // overwrites the other and both resolve; a component that never
        // registered the handle stays foreign (code 2, §19).
        let mut comp_a = Component::new();
        let mut comp_b = Component::new();
        let mut comp_c = Component::new();
        let model = 777u64;
        record_volumetric_model(&mut comp_a, model);
        record_volumetric_model(&mut comp_b, model);

        add_volumetric_model_to_mesh(
            &mut comp_a,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();
        add_volumetric_model_to_mesh(
            &mut comp_b,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();

        let err = add_volumetric_model_to_mesh(
            &mut comp_c,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(matches!(err, FeatureError::InternalValidation(_)));
    }

    #[test]
    fn to_mesh_creation_accepts_the_closed_range_edges() {
        // §19.3: "an expression that evaluates to exactly 0 or 1 at creation
        // passes there" — the creation re-check is the CLOSED range [0, 1],
        // unlike the setter's open range. The model layer cannot evaluate an
        // expression, so the edges are reachable only through an unevaluated
        // expression (which bypasses both checks, CF-208); the real-edge path
        // is exercised by the setter tests above.
        let mut comp = Component::new();
        let mut input = VolumetricModelToMeshFeatures::create_input(fresh_model(&mut comp));
        input.set_is_small_shells_removed(true);
        input
            .set_small_shell_threshold(Some(ValueInput::Real(0.5)))
            .unwrap();
        add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
        assert_eq!(VolumetricModelToMeshFeatures::new(&comp).count(), 1);
    }

    #[test]
    fn to_mesh_feature_setters_run_the_gate() {
        let mut comp = Component::new();
        let model = fresh_model(&mut comp);
        let id = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();

        // The null/type check runs before the gate (§1.6 precedent; the
        // setter's order is settled): a null model fails with code 2 even
        // when not rolled back.
        let err =
            VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        // Then the roll-back gate: code 3 when not rolled back.
        let own = fresh_model(&mut comp);
        let err = VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, Some(own))
            .unwrap_err();
        assert!(matches!(err, FeatureError::NotRolledBack));
        let err = VolumetricModelToMeshFeature::set_refinement_type(&mut comp, id, 9).unwrap_err();
        // The enum check runs before the gate: code 2.
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        // Rolled to the feature: the setters succeed and store.
        comp.roll_to(id).unwrap();
        VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, Some(own)).unwrap();
        VolumetricModelToMeshFeature::set_refinement_type(&mut comp, id, 1).unwrap();
        VolumetricModelToMeshFeature::set_meshing_approach(&mut comp, id, 1).unwrap();
        VolumetricModelToMeshFeature::set_is_volumetric_model_removed(&mut comp, id, false)
            .unwrap();
        VolumetricModelToMeshFeature::set_is_small_shells_removed(&mut comp, id, true).unwrap();
        VolumetricModelToMeshFeature::set_is_compute_suspended(&mut comp, id, true).unwrap();
        let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.volumetric_model(), Some(Some(own)));
        assert_eq!(
            view.refinement_type(),
            Some(VolumetricMeshRefinementTypes::Medium)
        );
        assert_eq!(
            view.meshing_approach(),
            Some(VolumetricMeshingApproachTypes::Original)
        );
        assert_eq!(view.is_volumetric_model_removed(), Some(false));
        assert_eq!(view.is_small_shells_removed(), Some(true));
        assert_eq!(view.is_compute_suspended(), Some(true));
    }

    #[test]
    fn set_volumetric_model_rejects_foreign_models() {
        // The model resolution runs after the gate (§19.3 settled order): a
        // model outside the component fails with code 2 even when rolled back.
        let mut comp = Component::new();
        let model = fresh_model(&mut comp);
        let id = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();
        comp.roll_to(id).unwrap();
        let mut other = Component::new();
        let foreign = fresh_model(&mut other);
        let err = VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, Some(foreign))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // The component's own model succeeds.
        let own = fresh_model(&mut comp);
        VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, Some(own)).unwrap();
        let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.volumetric_model(), Some(Some(own)));
    }

    #[test]
    fn to_mesh_setters_validate_feature_existence_and_class() {
        // Finding 12: a missing handle fails the shared gate (the lookup
        // reads Missing, not Direct) and a handle of another class fails the
        // class check — neither setter reports success without updating
        // anything.
        let mut comp = Component::new();
        let model = fresh_model(&mut comp);
        let id = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();

        // A foreign handle (missing in this collection): the gate fails with
        // code 3 before any mutation.
        let mut other = Component::new();
        let foreign = other.add_feature(FeatureClass::Box);
        let own = fresh_model(&mut comp);
        let err = VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, foreign, Some(own))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // A handle of another class, rolled back so the gate passes: the
        // class check fails with code 3.
        let other_class = comp.add_feature(FeatureClass::Box);
        comp.roll_to(other_class).unwrap();
        let candidate = fresh_model(&mut comp);
        let err = VolumetricModelToMeshFeature::set_volumetric_model(
            &mut comp,
            other_class,
            Some(candidate),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The to-mesh feature's own state is untouched by both failures.
        let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.volumetric_model(), Some(Some(model)));

        // Contrast: rolled back, the same setter on the real to-mesh feature
        // succeeds — the rejections above were class-specific, not gate-wide.
        comp.roll_to(id).unwrap();
        let replacement = fresh_model(&mut comp);
        VolumetricModelToMeshFeature::set_volumetric_model(&mut comp, id, Some(replacement))
            .unwrap();
        let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.volumetric_model(), Some(Some(replacement)));
    }

    #[test]
    fn direct_to_mesh_features_carry_no_state_but_keep_the_roles() {
        let mut comp = Component::new_direct();
        let model = fresh_model(&mut comp);
        let id = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();
        let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
        // §6.3: direct features have no state; the readbacks return null.
        assert!(view.volumetric_model().is_none());
        assert!(view.refinement_type().is_none());
        assert!(view.mesh_body().is_none());
        // The role parameters exist on both design kinds (the shared add body
        // allocates them; CF-202).
        assert!(view.element_size().is_some());
        assert!(view.small_shell_threshold().is_some());
        // The gate always fails on a direct feature.
        let err = VolumetricModelToMeshFeature::set_is_compute_suspended(&mut comp, id, true)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NotRolledBack));
    }

    #[test]
    fn collections_index_by_creation_order() {
        let mut comp = Component::new();
        let first = fresh_body(&mut comp);
        let second = fresh_body(&mut comp);
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(first)).unwrap();
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(second)).unwrap();
        let views = VolumetricModelFeatures::new(&comp);
        assert_eq!(views.count(), 2);
        assert_eq!(
            views.item(1).unwrap().id(),
            views.item_by_name("Volumetric Model2").unwrap().id()
        );
        assert!(views.item(2).is_err());
        assert!(views.item_by_name("nope").is_none());
    }

    #[test]
    fn class_types_and_name_keys() {
        assert_eq!(
            FeatureClass::VolumetricModel.class_type(),
            "cw::fusion::VolumetricModelFeature"
        );
        assert_eq!(
            FeatureClass::VolumetricCustom.class_type(),
            "cw::fusion::VolumetricCustomFeature"
        );
        assert_eq!(
            FeatureClass::VolumetricModelToMesh.class_type(),
            "cw::fusion::VolumetricModelToMeshFeature"
        );
        // The name keys are provisional (§23.3 silent, CF-201); the classes
        // carry nativeObject, so they are proxyable like every modelled class
        // outside the exclusion list.
        assert!(FeatureClass::VolumetricModel.is_proxyable());
        assert!(FeatureClass::VolumetricCustom.is_proxyable());
        assert!(FeatureClass::VolumetricModelToMesh.is_proxyable());
        // No initial roles in the §24.6 table; the to-mesh roles are passed
        // explicitly at add (CF-202).
        assert!(
            FeatureClass::VolumetricModel
                .initial_parameter_roles()
                .is_empty()
        );
        assert!(
            FeatureClass::VolumetricCustom
                .initial_parameter_roles()
                .is_empty()
        );
        assert!(
            FeatureClass::VolumetricModelToMesh
                .initial_parameter_roles()
                .is_empty()
        );
    }

    #[test]
    fn a_deleted_asset_no_longer_resolves() {
        // Finding 4: the asset tables follow the asset lifecycle. A body or
        // model forgotten at deletion no longer lies in the component, so
        // the same-component checks refuse it (code 3 for the model feature,
        // code 2 for the to-mesh feature); a fresh registration restores it.
        let mut comp = Component::new();
        let body = fresh_body(&mut comp);
        let model = fresh_model(&mut comp);
        assert!(forget_boundary_body(&mut comp, body));
        assert!(!forget_boundary_body(&mut comp, body));
        assert!(forget_volumetric_model(&mut comp, model));

        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        // A mesh boundary body follows the same lifecycle.
        let mesh = VolumetricBoundaryBody::MeshBody(4_000_001);
        record_boundary_body(&mut comp, mesh);
        assert!(forget_boundary_body(&mut comp, mesh));
        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(mesh))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        record_boundary_body(&mut comp, body);
        assert!(
            add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body)).is_ok()
        );
    }

    #[test]
    fn a_boundary_body_a_remove_has_removed_is_refused() {
        // §3.5: the boundary body resolves in the current timeline state. A
        // registered body an active Remove has removed is absent (code 3);
        // rolled back before the Remove it resolves again.
        let mut comp = Component::new();
        let body = fresh_body(&mut comp);
        let VolumetricBoundaryBody::BRepBody(brep) = body else {
            unreachable!("fresh_body registers a BRep body");
        };
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(brep)),
        )
        .unwrap();
        let err = add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(
            add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body)).is_ok()
        );
    }
}
