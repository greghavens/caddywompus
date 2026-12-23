//! The three volumetric feature families (M-Z §19): `VolumetricModelFeatures`,
//! `VolumetricCustomFeatures` and `VolumetricModelToMeshFeatures`, with their
//! feature views and inputs.
//!
//! - The three families are always available: there is no licence check.
//! - A volumetric model feature creates its model when it is added; the model
//!   carries the bounds of the boundary body. The model's handle is the
//!   feature's index, registered in the owning component.
//! - A boundary body is identified together with the component it came from:
//!   an input built from another component's body is refused at `add` even
//!   when this component holds a body with the same index.
//! - The to-mesh feature computes its element size when it is added: with the
//!   boundary body's extents `dx`, `dy`, `dz` in model space, the size for a
//!   side resolution `r` is `cbrt((dx/r)(dy/r)(dz/r))`. High uses 256, Medium
//!   128 and Low 64. A custom size `s` of 0 or less uses 1024; otherwise the
//!   resolution `trunc(cbrt((dx/s)(dy/s)(dz/s)) + 0.5)` is clamped to
//!   [32, 1024], and `s` is kept when it is already in range.
//! - A value input is read as a real, or as the leading number of its text
//!   (units ignored); text with no leading number is an unexpected failure.
//! - The to-mesh feature owns two parameters, in order: `Element Size` (a
//!   length) and `Small Mesh Threshold` (unitless).

use cw_topology::BodyId;

use crate::component::{Component, ComponentId};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;
use crate::rollback::RollBackState;

// ---------------------------------------------------------------------------
// The boundary-body and volumetric-model ownership
// ---------------------------------------------------------------------------

/// Records that `body` lies in `comp` (the topology or mesh layer's
/// body-creation event).
pub fn record_boundary_body(comp: &mut Component, body: VolumetricBoundaryBody) {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.register_body(body),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.register_mesh_body(mesh),
    }
}

/// Forgets `body` in `comp` (the body-deletion event). Returns whether it was
/// registered.
pub fn forget_boundary_body(comp: &mut Component, body: VolumetricBoundaryBody) -> bool {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.unregister_body(body),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.unregister_mesh_body(mesh),
    }
}

/// Whether `body` resolves as a live body of `comp` in the current timeline
/// state: a BRep body must be registered and not removed by an active Remove
/// (§3.5); a mesh body must be registered.
fn body_resolves(comp: &Component, body: VolumetricBoundaryBody) -> bool {
    match body {
        VolumetricBoundaryBody::BRepBody(body) => comp.resolve_body(body).is_some(),
        VolumetricBoundaryBody::MeshBody(mesh) => comp.owns_mesh_body(mesh),
    }
}

/// Records the volumetric model `model` in `comp` (the volume layer's
/// model-creation event).
pub fn record_volumetric_model(comp: &mut Component, model: u64) {
    comp.register_volumetric_model(model);
}

/// Forgets the volumetric model `model` in `comp` (the model-deletion event).
/// Returns whether it was registered.
pub fn forget_volumetric_model(comp: &mut Component, model: u64) -> bool {
    comp.unregister_volumetric_model(model)
}

/// The model feature that owns the live volumetric model `model` in `comp`.
fn live_model(comp: &Component, model: u64) -> Option<FeatureId> {
    if !comp.owns_volumetric_model(model) {
        return None;
    }
    comp.iter_creation_order()
        .filter(|f| f.class() == FeatureClass::VolumetricModel)
        .find(|f| {
            comp.volumetric_model_state(f.id())
                .is_some_and(|s| s.model() == model)
        })
        .map(Feature::id)
}

/// The model of `comp` built on `body`, when there is one.
fn model_of_body(comp: &Component, body: VolumetricBoundaryBody) -> Option<&VolumetricModelState> {
    comp.iter_creation_order()
        .filter(|f| f.class() == FeatureClass::VolumetricModel)
        .filter_map(|f| comp.volumetric_model_state(f.id()))
        .find(|s| s.boundary_body == body)
}

/// Reads a value input as a number: a real as it is, a text by its leading
/// number with any unit ignored.
///
/// # Errors
/// Code 1 for a text with no leading number.
pub(crate) fn read_number(value: &ValueInput) -> Result<f64, FeatureError> {
    match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => {
            let text = text.trim_start();
            let bytes = text.as_bytes();
            let mut end = 0;
            if end < bytes.len() && (bytes[end] == b'+' || bytes[end] == b'-') {
                end += 1;
            }
            let digits_start = end;
            while end < bytes.len() && (bytes[end].is_ascii_digit() || bytes[end] == b'.') {
                end += 1;
            }
            if end == digits_start {
                return Err(FeatureError::Unexpected("the value has no leading number"));
            }
            if end < bytes.len() && (bytes[end] == b'e' || bytes[end] == b'E') {
                let mut exp = end + 1;
                if exp < bytes.len() && (bytes[exp] == b'+' || bytes[exp] == b'-') {
                    exp += 1;
                }
                let exp_digits = exp;
                while exp < bytes.len() && bytes[exp].is_ascii_digit() {
                    exp += 1;
                }
                if exp > exp_digits {
                    end = exp;
                }
            }
            text[..end]
                .parse::<f64>()
                .map_err(|_| FeatureError::Unexpected("the value has no leading number"))
        }
    }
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
/// mesh body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricBoundaryBody {
    /// A BRep body.
    BRepBody(BodyId),
    /// A mesh body.
    MeshBody(u64),
}

/// The entity a custom-feature input is built from (§19.2 `createInput`): a
/// volumetric model, or a boundary body that already has one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VolumetricCustomEntity {
    /// A volumetric model.
    VolumetricModel(u64),
    /// A boundary body.
    BoundaryBody(VolumetricBoundaryBody),
}

// ---------------------------------------------------------------------------
// The input objects (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The `VolumetricModelFeatureInput` (§19.1).
#[derive(Clone, Debug, Default)]
pub struct VolumetricModelFeatureInput {
    boundary_body: Option<VolumetricBoundaryBody>,
    origin: Option<ComponentId>,
    target_base_feature: Option<FeatureId>,
}

impl VolumetricModelFeatureInput {
    /// An input with no boundary body.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            boundary_body: None,
            origin: None,
            target_base_feature: None,
        }
    }

    /// `boundaryBody` (get, §19.1): null until set.
    #[must_use]
    pub const fn boundary_body(&self) -> Option<&VolumetricBoundaryBody> {
        self.boundary_body.as_ref()
    }

    /// `boundaryBody` (set, §19.1): the body is taken from `owner`, the
    /// component it lies in.
    ///
    /// # Errors
    /// Code 2 for a null body; code 3 for a body that names nothing in
    /// `owner`.
    pub fn set_boundary_body(
        &mut self,
        owner: &Component,
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<(), FeatureError> {
        let Some(boundary_body) = boundary_body else {
            return Err(FeatureError::InternalValidation("boundaryBody"));
        };
        if !body_resolves(owner, boundary_body) {
            return Err(FeatureError::InvalidArgument("boundaryBody"));
        }
        self.boundary_body = Some(boundary_body);
        self.origin = Some(owner.id());
        Ok(())
    }

    /// `targetBaseFeature` (get): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set): stores the reference; null clears it.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }
}

/// The `VolumetricCustomFeatureInput` (§19.2).
#[derive(Clone, Debug, Default)]
pub struct VolumetricCustomFeatureInput {
    boundary_body: Option<VolumetricBoundaryBody>,
    volumetric_model: Option<u64>,
    origin: Option<ComponentId>,
    target_base_feature: Option<FeatureId>,
}

impl VolumetricCustomFeatureInput {
    /// An input with nothing set.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            boundary_body: None,
            volumetric_model: None,
            origin: None,
            target_base_feature: None,
        }
    }

    /// `boundaryBody` (get, §19.2).
    #[must_use]
    pub const fn boundary_body(&self) -> Option<&VolumetricBoundaryBody> {
        self.boundary_body.as_ref()
    }

    /// `boundaryBody` (set, §19.2): the body is taken from `owner`.
    ///
    /// # Errors
    /// Code 2 for a null body.
    pub fn set_boundary_body(
        &mut self,
        owner: &Component,
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<(), FeatureError> {
        let Some(boundary_body) = boundary_body else {
            return Err(FeatureError::InternalValidation("boundaryBody"));
        };
        self.boundary_body = Some(boundary_body);
        self.origin = Some(owner.id());
        Ok(())
    }

    /// `volumetricModel` (get, §19.2).
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }

    /// `volumetricModel` (set, §19.2): a model of `owner` also sets the
    /// boundary body it was built on.
    ///
    /// # Errors
    /// Code 2 for a null model.
    pub fn set_volumetric_model(
        &mut self,
        owner: &Component,
        model: Option<u64>,
    ) -> Result<(), FeatureError> {
        let Some(model) = model else {
            return Err(FeatureError::InternalValidation("volumetricModel"));
        };
        self.volumetric_model = Some(model);
        if let Some(feature) = live_model(owner, model)
            && let Some(state) = owner.volumetric_model_state(feature)
        {
            self.boundary_body = Some(state.boundary_body);
            self.origin = Some(owner.id());
        }
        Ok(())
    }

    /// `targetBaseFeature` (get): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set): stores the reference; null clears it.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }
}

/// The `VolumetricModelToMeshFeatureInput` (§19.3). Defaults: refinement
/// Low, meshing approach Advanced, the source model removed, small shells
/// kept, compute not suspended, no element size, threshold 0.02.
#[derive(Clone, Debug)]
pub struct VolumetricModelToMeshFeatureInput {
    volumetric_model: Option<u64>,
    origin: Option<ComponentId>,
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
    /// An input with the defaults and no model.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            volumetric_model: None,
            origin: None,
            refinement_type: VolumetricMeshRefinementTypes::Low,
            element_size: None,
            meshing_approach: VolumetricMeshingApproachTypes::Advanced,
            is_volumetric_model_removed: true,
            is_small_shells_removed: false,
            small_shell_threshold: ValueInput::Real(0.02),
            is_compute_suspended: false,
        }
    }

    /// `volumetricModel` (get, §19.3).
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }

    /// `volumetricModel` (set, §19.3): the model must be a live model of
    /// `owner`.
    ///
    /// # Errors
    /// Code 2 for a null model or one that is not a live model of `owner`.
    pub fn set_volumetric_model(
        &mut self,
        owner: &Component,
        model: Option<u64>,
    ) -> Result<(), FeatureError> {
        let Some(model) = model else {
            return Err(FeatureError::InternalValidation("volumetricModel"));
        };
        if live_model(owner, model).is_none() {
            return Err(FeatureError::InternalValidation(
                "the value is not a volumetric model of this component",
            ));
        }
        self.volumetric_model = Some(model);
        self.origin = Some(owner.id());
        Ok(())
    }

    /// `refinementType` (get, §19.3): Low by default.
    #[must_use]
    pub const fn refinement_type(&self) -> VolumetricMeshRefinementTypes {
        self.refinement_type
    }

    /// `refinementType` (set, §19.3).
    ///
    /// # Errors
    /// Code 2 for a value outside 0..=3.
    pub fn set_refinement_type(&mut self, value: i32) -> Result<(), FeatureError> {
        self.refinement_type = VolumetricMeshRefinementTypes::from_api_value(value)?;
        Ok(())
    }

    /// `elementSize` (get, §19.3): unset by default; used only for Custom.
    #[must_use]
    pub const fn element_size(&self) -> Option<&ValueInput> {
        self.element_size.as_ref()
    }

    /// `elementSize` (set, §19.3).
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

    /// `meshingApproach` (get, §19.3): Advanced by default.
    #[must_use]
    pub const fn meshing_approach(&self) -> VolumetricMeshingApproachTypes {
        self.meshing_approach
    }

    /// `meshingApproach` (set, §19.3).
    ///
    /// # Errors
    /// Code 2 for a value outside 0..=1.
    pub fn set_meshing_approach(&mut self, value: i32) -> Result<(), FeatureError> {
        self.meshing_approach = VolumetricMeshingApproachTypes::from_api_value(value)?;
        Ok(())
    }

    /// `isVolumetricModelRemoved` (get, §19.3): true by default.
    #[must_use]
    pub const fn is_volumetric_model_removed(&self) -> bool {
        self.is_volumetric_model_removed
    }

    /// `isVolumetricModelRemoved` (set, §19.3).
    pub const fn set_is_volumetric_model_removed(&mut self, removed: bool) {
        self.is_volumetric_model_removed = removed;
    }

    /// `isSmallShellsRemoved` (get, §19.3): false by default.
    #[must_use]
    pub const fn is_small_shells_removed(&self) -> bool {
        self.is_small_shells_removed
    }

    /// `isSmallShellsRemoved` (set, §19.3).
    pub const fn set_is_small_shells_removed(&mut self, removed: bool) {
        self.is_small_shells_removed = removed;
    }

    /// `smallShellThreshold` (get, §19.3): 0.02 by default.
    #[must_use]
    pub const fn small_shell_threshold(&self) -> &ValueInput {
        &self.small_shell_threshold
    }

    /// `smallShellThreshold` (set, §19.3): a real must lie strictly between
    /// 0 and 1.
    ///
    /// # Errors
    /// Code 3 for a null value or a real outside (0, 1).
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

    /// `isComputeSuspended` (get, §19.3): false by default.
    #[must_use]
    pub const fn is_compute_suspended(&self) -> bool {
        self.is_compute_suspended
    }

    /// `isComputeSuspended` (set, §19.3).
    pub const fn set_is_compute_suspended(&mut self, suspended: bool) {
        self.is_compute_suspended = suspended;
    }
}

// ---------------------------------------------------------------------------
// The stored states
// ---------------------------------------------------------------------------

/// The stored state of a volumetric model feature (§19.1): the boundary
/// body, the model the feature created and the body's model-space extents.
#[derive(Clone, Debug)]
pub struct VolumetricModelState {
    boundary_body: VolumetricBoundaryBody,
    model: u64,
    extents: Option<[f64; 3]>,
}

impl VolumetricModelState {
    /// The boundary body (§19.1).
    #[must_use]
    pub const fn boundary_body(&self) -> &VolumetricBoundaryBody {
        &self.boundary_body
    }

    /// The volumetric model the feature created.
    #[must_use]
    pub const fn model(&self) -> u64 {
        self.model
    }

    /// The boundary body's extents along x, y and z, when its shape is known.
    #[must_use]
    pub const fn extents(&self) -> Option<[f64; 3]> {
        self.extents
    }
}

/// The stored state of a volumetric custom feature (§19.2).
#[derive(Clone, Debug)]
pub struct VolumetricCustomState {
    boundary_body: VolumetricBoundaryBody,
    volumetric_model: Option<u64>,
}

impl VolumetricCustomState {
    /// The boundary body (§19.2).
    #[must_use]
    pub const fn boundary_body(&self) -> &VolumetricBoundaryBody {
        &self.boundary_body
    }

    /// The volumetric model the input carried at creation.
    #[must_use]
    pub const fn volumetric_model(&self) -> Option<u64> {
        self.volumetric_model
    }
}

/// The stored state of a volumetric to-mesh feature (§19.3).
#[derive(Clone, Debug)]
pub struct VolumetricModelToMeshState {
    volumetric_model: u64,
    refinement_type: VolumetricMeshRefinementTypes,
    element_size_input: Option<ValueInput>,
    meshing_approach: VolumetricMeshingApproachTypes,
    is_volumetric_model_removed: bool,
    is_small_shells_removed: bool,
    is_compute_suspended: bool,
    /// The cube root of the model's extent product.
    scale: f64,
    /// The computed element size.
    element_size: f64,
    mesh_body: u64,
}

impl VolumetricModelToMeshState {
    /// The source volumetric model.
    #[must_use]
    pub const fn volumetric_model(&self) -> u64 {
        self.volumetric_model
    }

    /// The refinement type as requested.
    #[must_use]
    pub const fn requested_refinement_type(&self) -> VolumetricMeshRefinementTypes {
        self.refinement_type
    }

    /// The custom element size the input carried.
    #[must_use]
    pub const fn element_size_input(&self) -> Option<&ValueInput> {
        self.element_size_input.as_ref()
    }

    /// The computed element size, in cm.
    #[must_use]
    pub const fn element_size(&self) -> f64 {
        self.element_size
    }

    /// The meshing approach.
    #[must_use]
    pub const fn meshing_approach(&self) -> VolumetricMeshingApproachTypes {
        self.meshing_approach
    }

    /// Whether the source model is removed.
    #[must_use]
    pub const fn is_volumetric_model_removed(&self) -> bool {
        self.is_volumetric_model_removed
    }

    /// Whether small shells are removed.
    #[must_use]
    pub const fn is_small_shells_removed(&self) -> bool {
        self.is_small_shells_removed
    }

    /// Whether automatic recompute is suspended.
    #[must_use]
    pub const fn is_compute_suspended(&self) -> bool {
        self.is_compute_suspended
    }

    /// The mesh body the feature outputs.
    #[must_use]
    pub const fn mesh_body(&self) -> u64 {
        self.mesh_body
    }
}

// ---------------------------------------------------------------------------
// The element size (§19.3)
// ---------------------------------------------------------------------------

/// The side resolution of a refinement preset.
const fn preset_resolution(refinement: VolumetricMeshRefinementTypes) -> Option<f64> {
    match refinement {
        VolumetricMeshRefinementTypes::High => Some(256.0),
        VolumetricMeshRefinementTypes::Medium => Some(128.0),
        VolumetricMeshRefinementTypes::Low => Some(64.0),
        VolumetricMeshRefinementTypes::Custom => None,
    }
}

/// The element size for the model extents and the requested refinement.
///
/// # Errors
/// Code 1 for a custom size text with no leading number.
pub(crate) fn element_size_for(
    extents: [f64; 3],
    refinement: VolumetricMeshRefinementTypes,
    custom: Option<&ValueInput>,
) -> Result<f64, FeatureError> {
    let [dx, dy, dz] = extents;
    let for_resolution = |r: f64| ((dx / r) * (dy / r) * (dz / r)).cbrt();
    if let Some(r) = preset_resolution(refinement) {
        return Ok(for_resolution(r));
    }
    let Some(custom) = custom else {
        return Ok(for_resolution(1024.0));
    };
    let s = read_number(custom)?;
    if s <= 0.0 {
        return Ok(for_resolution(1024.0));
    }
    let resolution = (((dx / s) * (dy / s) * (dz / s)).cbrt() + 0.5).trunc();
    Ok(if resolution < 32.0 {
        for_resolution(32.0)
    } else if resolution > 1024.0 {
        for_resolution(1024.0)
    } else {
        s
    })
}

// ---------------------------------------------------------------------------
// The collection views (§19.1 to §19.3)
// ---------------------------------------------------------------------------

fn live_of_class(comp: &Component, class: FeatureClass) -> Vec<FeatureId> {
    comp.iter_creation_order()
        .filter(|f| f.class() == class)
        .map(Feature::id)
        .collect()
}

fn by_name(comp: &Component, class: FeatureClass, name: &str) -> Option<FeatureId> {
    live_of_class(comp, class)
        .into_iter()
        .find(|id| comp.feature(*id).is_some_and(|f| f.name() == name))
}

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

    /// `item(index)` (§19.1).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<VolumetricModelFeature<'a>, FeatureError> {
        let ids = live_of_class(self.comp, FeatureClass::VolumetricModel);
        let id = ids.get(index).ok_or(FeatureError::BadIndex)?;
        Ok(VolumetricModelFeature::new(self.comp, *id))
    }

    /// `count` (§19.1).
    #[must_use]
    pub fn count(&self) -> usize {
        live_of_class(self.comp, FeatureClass::VolumetricModel).len()
    }

    /// `itemByName(name)` (§19.1): the exact timeline name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricModelFeature<'a>> {
        by_name(self.comp, FeatureClass::VolumetricModel, name)
            .map(|id| VolumetricModelFeature::new(self.comp, id))
    }

    /// `createInput(boundaryBody)` (§19.1): the body is taken from `owner`.
    ///
    /// # Errors
    /// Code 3 for a body that names nothing in `owner`.
    pub fn create_input(
        owner: &Component,
        boundary_body: VolumetricBoundaryBody,
    ) -> Result<VolumetricModelFeatureInput, FeatureError> {
        Self::create_input_raw(owner, Some(boundary_body))
    }

    /// `createInput` from the raw API.
    ///
    /// # Errors
    /// Code 2 for a null body; code 3 for a body that names nothing.
    pub fn create_input_raw(
        owner: &Component,
        boundary_body: Option<VolumetricBoundaryBody>,
    ) -> Result<VolumetricModelFeatureInput, FeatureError> {
        let mut input = VolumetricModelFeatureInput::new();
        match input.set_boundary_body(owner, boundary_body) {
            Ok(()) => Ok(input),
            Err(err) => {
                record_feature_error(&err);
                Err(err)
            }
        }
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

    /// `item(index)` (§19.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<VolumetricCustomFeature<'a>, FeatureError> {
        let ids = live_of_class(self.comp, FeatureClass::VolumetricCustom);
        let id = ids.get(index).ok_or(FeatureError::BadIndex)?;
        Ok(VolumetricCustomFeature::new(self.comp, *id))
    }

    /// `count` (§19.2).
    #[must_use]
    pub fn count(&self) -> usize {
        live_of_class(self.comp, FeatureClass::VolumetricCustom).len()
    }

    /// `itemByName(name)` (§19.2): the exact timeline name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricCustomFeature<'a>> {
        self.item_by_name_raw(Some(name)).ok().flatten()
    }

    /// `itemByName` from the raw API: a direct design has no custom features
    /// and reads null.
    ///
    /// # Errors
    /// Code 3 for a null name.
    pub fn item_by_name_raw(
        &self,
        name: Option<&str>,
    ) -> Result<Option<VolumetricCustomFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullArgument("name"));
        };
        if !self.comp.is_parametric_component() {
            return Ok(None);
        }
        Ok(by_name(self.comp, FeatureClass::VolumetricCustom, name)
            .map(|id| VolumetricCustomFeature::new(self.comp, id)))
    }

    /// `createInput(entity)` (§19.2): the entity is taken from `owner`.
    #[must_use]
    pub fn create_input(
        owner: &Component,
        entity: VolumetricCustomEntity,
    ) -> VolumetricCustomFeatureInput {
        let mut input = VolumetricCustomFeatureInput::new();
        // Neither setter fails for a non-null value.
        let _ = match entity {
            VolumetricCustomEntity::VolumetricModel(model) => {
                input.set_volumetric_model(owner, Some(model))
            }
            VolumetricCustomEntity::BoundaryBody(body) => {
                input.set_boundary_body(owner, Some(body))
            }
        };
        input
    }

    /// `createInput` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn create_input_raw(
        owner: &Component,
        entity: Option<VolumetricCustomEntity>,
    ) -> Result<VolumetricCustomFeatureInput, FeatureError> {
        let Some(entity) = entity else {
            let err = FeatureError::NullArgument("entity");
            record_feature_error(&err);
            return Err(err);
        };
        Ok(Self::create_input(owner, entity))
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

    /// `item(index)` (§19.3).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<VolumetricModelToMeshFeature<'a>, FeatureError> {
        let ids = live_of_class(self.comp, FeatureClass::VolumetricModelToMesh);
        let id = ids.get(index).ok_or(FeatureError::BadIndex)?;
        Ok(VolumetricModelToMeshFeature::new(self.comp, *id))
    }

    /// `count` (§19.3).
    #[must_use]
    pub fn count(&self) -> usize {
        live_of_class(self.comp, FeatureClass::VolumetricModelToMesh).len()
    }

    /// `itemByName(name)` (§19.3): the exact timeline name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<VolumetricModelToMeshFeature<'a>> {
        by_name(self.comp, FeatureClass::VolumetricModelToMesh, name)
            .map(|id| VolumetricModelToMeshFeature::new(self.comp, id))
    }

    /// `createInput(volumetricModel)` (§19.3).
    #[must_use]
    pub fn create_input(owner: &Component, model: u64) -> VolumetricModelToMeshFeatureInput {
        Self::create_input_raw(owner, Some(model))
    }

    /// `createInput` from the raw API: the input is always returned; a model
    /// the setter refuses leaves it without a model and records code 2.
    #[must_use]
    pub fn create_input_raw(
        owner: &Component,
        model: Option<u64>,
    ) -> VolumetricModelToMeshFeatureInput {
        let mut input = VolumetricModelToMeshFeatureInput::new();
        if let Err(err) = input.set_volumetric_model(owner, model) {
            record_feature_error(&err);
        }
        input
    }
}

// ---------------------------------------------------------------------------
// The add paths (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// The to-mesh parameter roles, in order.
pub const ELEMENT_SIZE_ROLE: &str = "Element Size";
/// The small-shell threshold parameter role.
pub const SMALL_MESH_THRESHOLD_ROLE: &str = "Small Mesh Threshold";

fn with_record<T>(result: Result<T, FeatureError>) -> Result<T, FeatureError> {
    if let Err(err) = &result {
        record_feature_error(err);
    }
    result
}

/// `VolumetricModelFeatures.add(input)` (§19.1).
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_model(
    comp: &mut Component,
    input: &VolumetricModelFeatureInput,
) -> Result<FeatureId, FeatureError> {
    with_record(create_volumetric_model(comp, input))
}

/// The model creation, in check order: the target base feature; the body
/// never set; the body not live here; the body from another component; the
/// body already carrying a model (all code 3).
fn create_volumetric_model(
    comp: &mut Component,
    input: &VolumetricModelFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    let Some(body) = input.boundary_body else {
        return Err(FeatureError::RequestFailed(
            "the boundary body was never set",
        ));
    };
    if !body_resolves(comp, body) {
        return Err(FeatureError::RequestFailed(
            "the boundary body is not a live body of this component",
        ));
    }
    if input.origin != Some(comp.id()) {
        return Err(FeatureError::RequestFailed(
            "the boundary body belongs to another component",
        ));
    }
    if model_of_body(comp, body).is_some() {
        return Err(FeatureError::RequestFailed(
            "the boundary body already has a volumetric model",
        ));
    }
    let extents = match body {
        VolumetricBoundaryBody::BRepBody(b) => comp.body_geometry(b).map(|g| {
            let bb = g.bounding_box();
            [
                bb.max.x - bb.min.x,
                bb.max.y - bb.min.y,
                bb.max.z - bb.min.z,
            ]
        }),
        VolumetricBoundaryBody::MeshBody(_) => None,
    };
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::VolumetricModel, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::VolumetricModel, &[])
    };
    let model = id.index();
    comp.register_volumetric_model(model);
    comp.set_volumetric_model_state(
        id,
        VolumetricModelState {
            boundary_body: body,
            model,
            extents,
        },
    );
    Ok(id)
}

/// `VolumetricCustomFeatures.add(input)` (§19.2).
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_custom(
    comp: &mut Component,
    input: &VolumetricCustomFeatureInput,
) -> Result<FeatureId, FeatureError> {
    with_record(create_volumetric_custom(comp, input))
}

/// The custom creation, in check order: the target base feature (code 2);
/// the body never set (3); the body from another component (2); the body not
/// live here (2); no model on the body (3); a direct design (3); a custom
/// feature already on the body (3).
fn create_volumetric_custom(
    comp: &mut Component,
    input: &VolumetricCustomFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature
        && comp.check_target_base_feature(target).is_err()
    {
        return Err(FeatureError::InternalValidation(
            "the target base feature cannot take this feature",
        ));
    }
    let Some(body) = input.boundary_body else {
        return Err(FeatureError::RequestFailed(
            "the boundary body was never set",
        ));
    };
    if input.origin != Some(comp.id()) {
        return Err(FeatureError::InternalValidation(
            "the boundary body belongs to another component",
        ));
    }
    if !body_resolves(comp, body) {
        return Err(FeatureError::InternalValidation(
            "the boundary body does not resolve",
        ));
    }
    if model_of_body(comp, body).is_none() {
        return Err(FeatureError::RequestFailed(
            "the boundary body has no volumetric model",
        ));
    }
    if !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "custom volumetric features exist only in parametric designs",
        ));
    }
    let taken = comp
        .iter_creation_order()
        .filter(|f| f.class() == FeatureClass::VolumetricCustom)
        .filter_map(|f| comp.volumetric_custom_state(f.id()))
        .any(|s| s.boundary_body == body);
    if taken {
        return Err(FeatureError::RequestFailed(
            "the boundary body already carries a custom volumetric feature",
        ));
    }
    let id = comp.add_feature_with_roles(FeatureClass::VolumetricCustom, &[]);
    comp.set_volumetric_custom_state(
        id,
        VolumetricCustomState {
            boundary_body: body,
            volumetric_model: input.volumetric_model,
        },
    );
    Ok(id)
}

/// `VolumetricModelToMeshFeatures.add(input)` (§19.3).
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_volumetric_model_to_mesh(
    comp: &mut Component,
    input: &VolumetricModelToMeshFeatureInput,
) -> Result<FeatureId, FeatureError> {
    with_record(create_volumetric_model_to_mesh(comp, input))
}

/// The to-mesh creation, in check order: no live model of this component
/// (code 2); the element size (code 1 for an unreadable custom size, code 2
/// for a size of 0 or less, which a model with no known shape gives); the
/// threshold when small shells are removed (code 1 unreadable, code 2 outside
/// [0, 1]).
fn create_volumetric_model_to_mesh(
    comp: &mut Component,
    input: &VolumetricModelToMeshFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let model_feature = input
        .volumetric_model
        .filter(|_| input.origin == Some(comp.id()))
        .and_then(|m| live_model(comp, m))
        .ok_or(FeatureError::InternalValidation(
            "the input carries no volumetric model of this component",
        ))?;
    let model_state =
        comp.volumetric_model_state(model_feature)
            .ok_or(FeatureError::InternalValidation(
                "the volumetric model has no state",
            ))?;
    let model = model_state.model;
    let extents = model_state.extents.unwrap_or([0.0; 3]);
    let size = element_size_for(extents, input.refinement_type, input.element_size.as_ref())?;
    if size.is_nan() || size <= 0.0 {
        return Err(FeatureError::InternalValidation(
            "the computed element size is not positive",
        ));
    }
    let threshold = read_number(&input.small_shell_threshold)?;
    if input.is_small_shells_removed && !(0.0..=1.0).contains(&threshold) {
        return Err(FeatureError::InternalValidation(
            "the small shell threshold lies outside 0 to 1",
        ));
    }
    let scale = (extents[0] * extents[1] * extents[2]).cbrt();

    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::VolumetricModelToMesh, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::VolumetricModelToMesh, &[])
    };
    let size_param = comp.allocate_param_with_units(ELEMENT_SIZE_ROLE, "cm");
    comp.write_value(size_param, &ValueInput::Real(size));
    let threshold_param = comp.allocate_param_with_units(SMALL_MESH_THRESHOLD_ROLE, "");
    comp.write_bare_value(threshold_param, &ValueInput::Real(threshold));
    if let Some(f) = comp.feature_mut(id) {
        f.param_ids = vec![size_param, threshold_param];
    }
    let mesh_body = id.index();
    comp.register_mesh_body(mesh_body);
    comp.set_volumetric_model_to_mesh_state(
        id,
        VolumetricModelToMeshState {
            volumetric_model: model,
            refinement_type: input.refinement_type,
            element_size_input: input.element_size.clone(),
            meshing_approach: input.meshing_approach,
            is_volumetric_model_removed: input.is_volumetric_model_removed,
            is_small_shells_removed: input.is_small_shells_removed,
            is_compute_suspended: input.is_compute_suspended,
            scale,
            element_size: size,
            mesh_body,
        },
    );
    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature views (§19.1 to §19.3)
// ---------------------------------------------------------------------------

/// Whether the timeline marker sits at or before the feature, so its outputs
/// do not exist.
fn outputs_absent(comp: &Component, feature: FeatureId) -> bool {
    matches!(
        comp.rollback_state(feature),
        RollBackState::RolledBack | RollBackState::RolledBackSuppressed | RollBackState::PastMarker
    )
}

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

    /// `volumetricModel` (§19.1): the model the feature created.
    ///
    /// # Errors
    /// Code 3 while the timeline is rolled back to the feature; code 2 when
    /// the model does not resolve.
    pub fn volumetric_model(&self) -> Result<u64, FeatureError> {
        if outputs_absent(self.comp, self.feature) {
            return Err(FeatureError::RequestFailed(
                "the volumetric model does not exist while the timeline is rolled back",
            ));
        }
        self.state()
            .map(VolumetricModelState::model)
            .ok_or(FeatureError::InternalValidation(
                "the volumetric model does not resolve",
            ))
    }

    /// The boundary body (§19.1).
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

    /// `volumetricModel` (§19.2): the model of the feature's boundary body.
    #[must_use]
    pub fn volumetric_model(&self) -> Option<u64> {
        let body = self.state()?.boundary_body;
        model_of_body(self.comp, body).map(VolumetricModelState::model)
    }

    /// The boundary body (§19.2).
    #[must_use]
    pub fn boundary_body(&self) -> Option<&'a VolumetricBoundaryBody> {
        self.state().map(VolumetricCustomState::boundary_body)
    }

    /// The volumetric model the input carried at creation.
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

    fn param_by_role(&self, role: &str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        feature
            .parameters()
            .iter()
            .filter_map(|pid| self.comp.param(*pid))
            .find(|p| p.role() == role)
    }

    /// `volumetricModel` (§19.3): the source model, read while the timeline
    /// is rolled back to the feature.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to.
    pub fn volumetric_model(&self) -> Result<u64, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.state()
            .map(VolumetricModelToMeshState::volumetric_model)
            .ok_or(FeatureError::InternalValidation("the feature has no state"))
    }

    /// `refinementType` (§19.3): rebuilt from the computed element size: a
    /// side resolution of 64 reads Low, 128 Medium, 256 High, anything else
    /// Custom.
    ///
    /// # Errors
    /// Code 2 for a feature with no state; code 3 when the source model is
    /// removed.
    pub fn refinement_type(&self) -> Result<VolumetricMeshRefinementTypes, FeatureError> {
        let state = self
            .state()
            .ok_or(FeatureError::InternalValidation("the feature has no state"))?;
        if state.is_volumetric_model_removed {
            return Err(FeatureError::RequestFailed(
                "the source volumetric model was removed",
            ));
        }
        let resolution = (state.scale / state.element_size + 0.5).trunc();
        Ok(if resolution == 64.0 {
            VolumetricMeshRefinementTypes::Low
        } else if resolution == 128.0 {
            VolumetricMeshRefinementTypes::Medium
        } else if resolution == 256.0 {
            VolumetricMeshRefinementTypes::High
        } else {
            VolumetricMeshRefinementTypes::Custom
        })
    }

    /// `meshingApproach` (§19.3).
    #[must_use]
    pub fn meshing_approach(&self) -> Option<VolumetricMeshingApproachTypes> {
        self.state()
            .map(VolumetricModelToMeshState::meshing_approach)
    }

    /// `isVolumetricModelRemoved` (§19.3).
    #[must_use]
    pub fn is_volumetric_model_removed(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_volumetric_model_removed)
    }

    /// `isSmallShellsRemoved` (§19.3).
    #[must_use]
    pub fn is_small_shells_removed(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_small_shells_removed)
    }

    /// `isComputeSuspended` (§19.3).
    #[must_use]
    pub fn is_compute_suspended(&self) -> Option<bool> {
        self.state()
            .map(VolumetricModelToMeshState::is_compute_suspended)
    }

    /// `elementSize` (§19.3): the `Element Size` parameter, read while the
    /// timeline is rolled back to the feature.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to.
    pub fn element_size(&self) -> Result<&'a ModelParameter, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.param_by_role(ELEMENT_SIZE_ROLE)
            .ok_or(FeatureError::InternalValidation(
                "the element size parameter is gone",
            ))
    }

    /// `smallShellThreshold` (§19.3): the `Small Mesh Threshold` parameter,
    /// read while the timeline is rolled back to the feature.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to.
    pub fn small_shell_threshold(&self) -> Result<&'a ModelParameter, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.param_by_role(SMALL_MESH_THRESHOLD_ROLE)
            .ok_or(FeatureError::InternalValidation(
                "the small shell threshold parameter is gone",
            ))
    }

    /// The feature's parameters in order, without the roll-back read gate.
    #[must_use]
    pub fn parameters(&self) -> Vec<&'a ModelParameter> {
        self.comp
            .feature(self.feature)
            .map(|f| {
                f.parameters()
                    .iter()
                    .filter_map(|pid| self.comp.param(*pid))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// `meshBody` (§19.3): the mesh body the feature outputs.
    ///
    /// # Errors
    /// Code 3 while the timeline is rolled back to the feature; code 2 when
    /// the mesh body does not resolve.
    pub fn mesh_body(&self) -> Result<u64, FeatureError> {
        if outputs_absent(self.comp, self.feature) {
            return Err(FeatureError::RequestFailed(
                "the mesh body does not exist while the timeline is rolled back",
            ));
        }
        self.state()
            .map(VolumetricModelToMeshState::mesh_body)
            .filter(|m| self.comp.owns_mesh_body(*m))
            .ok_or(FeatureError::InternalValidation(
                "the mesh body does not resolve",
            ))
    }

    // -----------------------------------------------------------------------
    // The gated setters (§19.3)
    // -----------------------------------------------------------------------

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

    fn edit(
        comp: &mut Component,
        feature: FeatureId,
        change: impl FnOnce(&mut VolumetricModelToMeshState),
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        Self::require_to_mesh_feature(comp, feature)?;
        if let Some(s) = comp.volumetric_model_to_mesh_state_mut(feature) {
            change(s);
        }
        Ok(())
    }

    /// `volumetricModel` (set, §19.3).
    ///
    /// # Errors
    /// Code 2 for a null model; code 3 for a feature that cannot be edited;
    /// code 2 for a model that is not a live model of this component.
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
        if live_model(comp, model).is_none() {
            return Err(FeatureError::InternalValidation(
                "the value is not a volumetric model of this component",
            ));
        }
        Self::edit(comp, feature, |s| s.volumetric_model = model)
    }

    /// `refinementType` (set, §19.3).
    ///
    /// # Errors
    /// Code 2 for a value outside 0..=3; code 3 for a feature that cannot be
    /// edited.
    pub fn set_refinement_type(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let refinement = VolumetricMeshRefinementTypes::from_api_value(value)?;
        Self::edit(comp, feature, |s| s.refinement_type = refinement)
    }

    /// `meshingApproach` (set, §19.3).
    ///
    /// # Errors
    /// Code 2 for a value outside 0..=1; code 3 for a feature that cannot be
    /// edited.
    pub fn set_meshing_approach(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let approach = VolumetricMeshingApproachTypes::from_api_value(value)?;
        Self::edit(comp, feature, |s| s.meshing_approach = approach)
    }

    /// `isVolumetricModelRemoved` (set, §19.3).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_volumetric_model_removed(
        comp: &mut Component,
        feature: FeatureId,
        removed: bool,
    ) -> Result<(), FeatureError> {
        Self::edit(comp, feature, |s| s.is_volumetric_model_removed = removed)
    }

    /// `isSmallShellsRemoved` (set, §19.3).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_small_shells_removed(
        comp: &mut Component,
        feature: FeatureId,
        removed: bool,
    ) -> Result<(), FeatureError> {
        Self::edit(comp, feature, |s| s.is_small_shells_removed = removed)
    }

    /// `isComputeSuspended` (set, §19.3).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_compute_suspended(
        comp: &mut Component,
        feature: FeatureId,
        suspended: bool,
    ) -> Result<(), FeatureError> {
        Self::edit(comp, feature, |s| s.is_compute_suspended = suspended)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    #[test]
    fn leading_number_reading() {
        assert_eq!(read_number(&ValueInput::Real(0.3)).unwrap(), 0.3);
        assert_eq!(
            read_number(&ValueInput::Expression("2 mm".into())).unwrap(),
            2.0
        );
        assert_eq!(
            read_number(&ValueInput::Expression("0.5".into())).unwrap(),
            0.5
        );
        let err = read_number(&ValueInput::Expression("abc".into())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::UnexpectedError);
    }

    #[test]
    fn enum_ranges_fail_with_code_2() {
        assert_eq!(
            VolumetricMeshRefinementTypes::from_api_value(4)
                .unwrap_err()
                .code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            VolumetricMeshingApproachTypes::from_api_value(2)
                .unwrap_err()
                .code(),
            FeatureErrorCode::InternalValidationError
        );
    }
}
