//! Loads (§8): the per-load-case `Loads` collection, the load input classes, the
//! immutable [`VectorDefinition`] value object and the created [`Load`] objects.
//!
//! Every value is in internal units (cm, kg, s, rad, K): pressure in kg/(cm*s^2)
//! (1.0 = 100 Pa), force in kg*cm/s^2, moment in kg*cm^2/s^2, acceleration in
//! cm/s^2, convection coefficient in kg/(s^3*K), temperatures in K.
//!
//! The factories return `None` when creation fails; `add` re-checks every rule at
//! add time (the reference checks the accepted reference geometry when the input is
//! added, not at creation, §8.3). The radiation factory always fails with code 5
//! (U-2): it is declared but not implemented, and no range applies through the API.

use std::collections::BTreeMap;

use cw_math::Vector3;

use crate::constraints::OwnerId;
use crate::enums::{AngularGlobalDirectionModes, LoadTypes, StudyTypes, VectorDefinitionTypes};
use crate::error::{ErrorCode, NOT_IMPLEMENTED_MESSAGE, SimError};
use crate::reference::{EntityKind, EntityRef, EntityRegistry};

/// The modeling tolerance (§8.3): magnitudes at or below it are rejected by the
/// load setters and by `add` (1e-9 is rejected).
pub const MODELING_TOLERANCE: f64 = 1e-9;

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// Whether a vector's components are all finite (the reference rejects NaN and
/// infinite inputs everywhere a vector crosses the API boundary).
fn finite(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Whether a scalar is finite.
fn finite_scalar(v: f64) -> bool {
    v.is_finite()
}

/// An immutable direction definition (§8.3): the kind, the magnitude (may be
/// negative, which reverses the direction), the vector components for the Vector
/// type, the rotations for the Angles type and the direction reference for the
/// Angles and Reference types.
///
/// The type mapping is settled by the tests (`ForceLoad`, `MomentLoad`,
/// `GravityLoad`, U-20 a): `createByMagnitude` with no reference gives
/// **Normal** (the target entity implies the direction), with a reference gives
/// **Reference**; `createByVector` gives **Vector**; `createByAngles` gives
/// **Angles**. All three factories reject NaN and infinite inputs; the zero and
/// sub-tolerance rejections live on the load setters and at `add` (§8.3).
#[derive(Debug, Clone, PartialEq)]
pub struct VectorDefinition {
    pub(crate) kind: VectorDefinitionTypes,
    pub(crate) magnitude: f64,
    pub(crate) vector: Option<Vector3>,
    pub(crate) angles: Option<Vector3>,
    pub(crate) reference: Option<EntityRef>,
}

impl VectorDefinition {
    /// `type`: Normal (no reference), Vector, Angles or Reference.
    #[must_use]
    pub const fn kind(&self) -> VectorDefinitionTypes {
        self.kind
    }

    /// `magnitude`: may be negative for magnitude-based definitions, which
    /// reverses the direction; 0.0 for the Vector type.
    #[must_use]
    pub const fn magnitude(&self) -> f64 {
        self.magnitude
    }

    /// `vector`: the `Vector3D` components, for the Vector type.
    #[must_use]
    pub const fn vector(&self) -> Option<Vector3> {
        self.vector
    }

    /// `angles`: the rotations about the reference direction (rad), for the
    /// Angles type.
    #[must_use]
    pub const fn angles(&self) -> Option<Vector3> {
        self.angles
    }

    /// `reference`: the direction reference, for the Angles and Reference types.
    #[must_use]
    pub const fn reference(&self) -> Option<EntityRef> {
        self.reference
    }

    /// `createByMagnitude(magnitude, reference = null)`: with no reference the
    /// type is **Normal**, with a reference the type is **Reference**. NaN and
    /// infinite magnitudes and NaN/infinite reference components are refused
    /// (`None`); a reference entity itself is not geometry-checked here (§8.3:
    /// accepted reference geometry is checked when the input is added).
    #[must_use]
    pub fn create_by_magnitude(magnitude: f64, reference: Option<EntityRef>) -> Option<Self> {
        if !finite_scalar(magnitude) {
            return None;
        }
        let kind = if reference.is_some() {
            VectorDefinitionTypes::ReferenceVectorDefinitionType
        } else {
            VectorDefinitionTypes::NormalVectorDefinitionType
        };
        Some(Self {
            kind,
            magnitude,
            vector: None,
            angles: None,
            reference,
        })
    }

    /// `createByVector(vector)`: the **Vector** type; NaN and infinite components
    /// are refused (`None`).
    #[must_use]
    pub fn create_by_vector(vector: Vector3) -> Option<Self> {
        if !finite(vector) {
            return None;
        }
        Some(Self {
            kind: VectorDefinitionTypes::VectorVectorDefinitionType,
            magnitude: 0.0,
            vector: Some(vector),
            angles: None,
            reference: None,
        })
    }

    /// `createByAngles(magnitude, angles, reference = null)`: the **Angles**
    /// type; NaN and infinite inputs are refused (`None`).
    #[must_use]
    pub fn create_by_angles(
        magnitude: f64,
        angles: Vector3,
        reference: Option<EntityRef>,
    ) -> Option<Self> {
        if !finite_scalar(magnitude) || !finite(angles) {
            return None;
        }
        Some(Self {
            kind: VectorDefinitionTypes::AnglesVectorDefinitionType,
            magnitude,
            vector: None,
            angles: Some(angles),
            reference,
        })
    }
}

/// A load input (§8.1/§8.2): the kind set by the factory that created it, the
/// entities and the per-class optional properties.
///
/// The input setters run no kind checks (§8.2: entities must be one kind, checked
/// at `add`); the exception is `remotePosition`, which the reference refuses on
/// any load kind other than force and moment and refuses null or non-finite
/// positions on. Setting `remotePosition` on a force or moment
/// input is what makes the created load remote (U-19).
#[derive(Debug, Clone, PartialEq)]
pub struct LoadInput {
    kind: LoadTypes,
    entities: Vec<EntityRef>,
    /// `StructuralLoadInput.value` (pressure in kg/(cm*s^2) for the pressure
    /// input); 0.0 when the kind has no scalar value.
    value: f64,
    /// The direction definition (force, moment, bearing, fan flow rate) and the
    /// optional direction reference of a gravity / linear global input.
    definition: Option<VectorDefinition>,
    /// `StructuralLoadInput.remotePosition` (cm): set marks the load remote.
    remote_position: Option<Vector3>,
    /// The acceleration of a gravity or linear global input (cm/s^2).
    acceleration: Option<Vector3>,
    /// `AngularLoadInput` properties.
    direction_mode: AngularGlobalDirectionModes,
    angular_velocity: Option<Vector3>,
    angular_acceleration: Option<Vector3>,
    axis_location: Option<Vector3>,
    location_reference: Option<EntityRef>,
    direction_reference: Option<EntityRef>,
    /// `AppliedTemperatureLoadInput.temperature` (K, >= 0).
    temperature: Option<f64>,
    /// `ThermalConvectionLoadInput`: coefficient (> 0) and ambient (K, >= 0).
    convection_coefficient: Option<f64>,
    ambient_temperature: Option<f64>,
    /// `ThermalLoadInput` (hidden): emissivity, heat power and the per-unit flags.
    emissivity: Option<f64>,
    heat_power: Option<f64>,
    is_per_unit_volume: bool,
    is_per_unit_area: bool,
    /// `CoolingLoadInput` (hidden): simplify flag.
    is_simplify: bool,
    /// The identity stamp: an input created for another load case fails with
    /// code 3 at `add` (§8.1).
    owner: OwnerId,
}

impl LoadInput {
    /// An empty input of the given kind stamped with `owner`; the `Loads`
    /// factories fill in the per-class properties.
    #[must_use]
    pub const fn new(kind: LoadTypes, owner: OwnerId) -> Self {
        Self {
            kind,
            entities: Vec::new(),
            value: 0.0,
            definition: None,
            remote_position: None,
            acceleration: None,
            direction_mode: AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode,
            angular_velocity: None,
            angular_acceleration: None,
            axis_location: None,
            location_reference: None,
            direction_reference: None,
            temperature: None,
            convection_coefficient: None,
            ambient_temperature: None,
            emissivity: None,
            heat_power: None,
            is_per_unit_volume: false,
            is_per_unit_area: false,
            is_simplify: false,
            owner,
        }
    }

    /// `type`: the kind set by the factory that created the input.
    #[must_use]
    pub const fn kind(&self) -> LoadTypes {
        self.kind
    }

    /// The identity stamp the collection compares at `add`.
    #[must_use]
    pub const fn owner(&self) -> OwnerId {
        self.owner
    }

    /// `entities`: the referenced geometry; the one-kind rule is checked at
    /// `add` (§8.2), the input setter stores verbatim.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set; the input runs no checks (§8.2).
    pub fn set_entities(&mut self, entities: Vec<EntityRef>) {
        self.entities = entities;
    }

    /// `StructuralLoadInput.value` (scalar, e.g. pressure); stored verbatim, the
    /// range rules (pressure: 0.0 and NaN fail) are checked at `add` and on the
    /// created load.
    pub fn set_value(&mut self, value: f64) {
        self.value = value;
    }

    /// `StructuralLoadInput.value` snapshot.
    #[must_use]
    pub const fn value(&self) -> f64 {
        self.value
    }

    /// `vectorDefinition`: the direction definition (or, for a gravity / linear
    /// global input, the direction reference carrier); stored verbatim.
    pub fn set_vector_definition(&mut self, definition: Option<VectorDefinition>) {
        self.definition = definition;
    }

    /// `vectorDefinition` snapshot.
    #[must_use]
    pub const fn vector_definition(&self) -> Option<&VectorDefinition> {
        self.definition.as_ref()
    }

    /// `StructuralLoadInput.remotePosition` (cm): setting it on a force or moment
    /// input is what makes the created load remote (U-19); any other load kind
    /// fails with code 3, and null or non-finite positions fail with code 3.
    pub fn set_remote_position(&mut self, v: Option<Vector3>) -> Result<bool, SimError> {
        if self.kind != LoadTypes::ForceLoadType && self.kind != LoadTypes::MomentLoadType {
            return Err(bad_api(
                "remotePosition is only supported on force and moment loads",
            ));
        }
        match v {
            None => Err(bad_api("remotePosition is null")),
            Some(v) if !finite(v) => Err(bad_api("remotePosition is not finite")),
            Some(v) => {
                self.remote_position = Some(v);
                Ok(true)
            }
        }
    }

    /// `remotePosition` snapshot.
    #[must_use]
    pub const fn remote_position(&self) -> Option<Vector3> {
        self.remote_position
    }

    /// The gravity / linear global acceleration (cm/s^2), as the factory stored
    /// it; non-finite components were refused at creation.
    #[must_use]
    pub const fn acceleration(&self) -> Option<Vector3> {
        self.acceleration
    }

    /// `AngularLoadInput.directionMode`.
    #[must_use]
    pub const fn direction_mode(&self) -> AngularGlobalDirectionModes {
        self.direction_mode
    }

    /// `directionMode` set; on the input this changes nothing else (§8.2).
    pub fn set_direction_mode(&mut self, mode: AngularGlobalDirectionModes) {
        self.direction_mode = mode;
    }

    /// `angularVelocity` (rad/s).
    #[must_use]
    pub const fn angular_velocity(&self) -> Option<Vector3> {
        self.angular_velocity
    }

    /// `angularVelocity` set; `add` requires at least one of velocity and
    /// acceleration and a given one must be non-zero.
    pub fn set_angular_velocity(&mut self, v: Option<Vector3>) {
        self.angular_velocity = v;
    }

    /// `angularAcceleration` (rad/s^2).
    #[must_use]
    pub const fn angular_acceleration(&self) -> Option<Vector3> {
        self.angular_acceleration
    }

    /// `angularAcceleration` set.
    pub fn set_angular_acceleration(&mut self, v: Option<Vector3>) {
        self.angular_acceleration = v;
    }

    /// `axisLocation` (cm).
    #[must_use]
    pub const fn axis_location(&self) -> Option<Vector3> {
        self.axis_location
    }

    /// `axisLocation` set.
    pub fn set_axis_location(&mut self, v: Option<Vector3>) {
        self.axis_location = v;
    }

    /// `locationReference`: required in every mode; null is not accepted at
    /// `add` and cannot be cleared on the load (§8.2).
    #[must_use]
    pub const fn location_reference(&self) -> Option<EntityRef> {
        self.location_reference
    }

    /// `locationReference` set.
    pub fn set_location_reference(&mut self, r: Option<EntityRef>) {
        self.location_reference = r;
    }

    /// `directionReference`: only allowed (and then required) in Normal mode;
    /// on the input, setting it does **not** change `directionMode` (§8.2).
    #[must_use]
    pub const fn direction_reference(&self) -> Option<EntityRef> {
        self.direction_reference
    }

    /// `directionReference` set; the input keeps its mode (§8.2).
    pub fn set_direction_reference(&mut self, r: Option<EntityRef>) {
        self.direction_reference = r;
    }

    /// `AppliedTemperatureLoadInput.temperature` (K).
    #[must_use]
    pub const fn temperature(&self) -> Option<f64> {
        self.temperature
    }

    /// `temperature` set; the finite and >= 0 rules are checked at `add` and on
    /// the created load.
    pub fn set_temperature(&mut self, t: f64) {
        self.temperature = Some(t);
    }

    /// `ThermalConvectionLoadInput.convectionCoefficient`.
    #[must_use]
    pub const fn convection_coefficient(&self) -> Option<f64> {
        self.convection_coefficient
    }

    /// `convectionCoefficient` set; the finite and > 0 rules are checked at
    /// `add` and on the created load.
    pub fn set_convection_coefficient(&mut self, c: f64) {
        self.convection_coefficient = Some(c);
    }

    /// `ambientTemperature` (K), shared by the convection and the hidden thermal
    /// input classes.
    #[must_use]
    pub const fn ambient_temperature(&self) -> Option<f64> {
        self.ambient_temperature
    }

    /// `ambientTemperature` set; the finite and >= 0 rules are checked at `add`
    /// and on the created load.
    pub fn set_ambient_temperature(&mut self, t: f64) {
        self.ambient_temperature = Some(t);
    }

    /// `ThermalLoadInput.emissivity` (dimensionless; radiation only).
    #[must_use]
    pub const fn emissivity(&self) -> Option<f64> {
        self.emissivity
    }

    /// `emissivity` set.
    pub fn set_emissivity(&mut self, e: f64) {
        self.emissivity = Some(e);
    }

    /// `ThermalLoadInput.heatPower` (internal heat: kg*cm^2/s^3 or per volume;
    /// surface heat: per area).
    #[must_use]
    pub const fn heat_power(&self) -> Option<f64> {
        self.heat_power
    }

    /// `heatPower` set.
    pub fn set_heat_power(&mut self, p: f64) {
        self.heat_power = Some(p);
    }

    /// `isPerUnitVolume` (internal heat).
    #[must_use]
    pub const fn is_per_unit_volume(&self) -> bool {
        self.is_per_unit_volume
    }

    /// `isPerUnitVolume` set.
    pub fn set_is_per_unit_volume(&mut self, per_unit: bool) {
        self.is_per_unit_volume = per_unit;
    }

    /// `isPerUnitArea` (surface heat).
    #[must_use]
    pub const fn is_per_unit_area(&self) -> bool {
        self.is_per_unit_area
    }

    /// `isPerUnitArea` set.
    pub fn set_is_per_unit_area(&mut self, per_unit: bool) {
        self.is_per_unit_area = per_unit;
    }

    /// `CoolingLoadInput.isSimplify`.
    #[must_use]
    pub const fn is_simplify(&self) -> bool {
        self.is_simplify
    }

    /// `isSimplify` set.
    pub fn set_is_simplify(&mut self, simplify: bool) {
        self.is_simplify = simplify;
    }
}

/// The radiation factory's fixed failure: code 5 with the one shared
/// developer message (U-2). The factory is declared but not implemented, so no
/// range applies through the API and the input is never created.
#[must_use]
pub fn radiation_factory_error() -> SimError {
    SimError::new(ErrorCode::OperationFailed, NOT_IMPLEMENTED_MESSAGE)
}

/// Whether two cylindrical-face axes are coaxial: the directions parallel and
/// the point of one on the axis line of the other (the bearing rule of §8.1
/// fails a non-coaxial pair).
fn axes_coaxial(a: (Vector3, Vector3), b: (Vector3, Vector3)) -> bool {
    let cross = a.1.cross(b.1);
    let dir_scale = a.1.length() * b.1.length();
    if dir_scale <= 0.0 || cross.length() > MODELING_TOLERANCE * dir_scale {
        return false;
    }
    let d = b.0 - a.0;
    let c2 = d.cross(a.1);
    c2.length() <= MODELING_TOLERANCE * d.length() * a.1.length()
}

/// The definition rules shared by the force, moment, bearing, fan and heat-sink
/// setters and by `add` (§8.3): the magnitude-based kinds reject a zero
/// magnitude and magnitudes at or below the modeling tolerance, the Vector kind
/// rejects a zero vector; NaN and infinite components were refused at creation.
fn validate_definition(def: &VectorDefinition) -> Result<(), SimError> {
    match def.kind() {
        VectorDefinitionTypes::NormalVectorDefinitionType
        | VectorDefinitionTypes::ReferenceVectorDefinitionType
        | VectorDefinitionTypes::AnglesVectorDefinitionType => {
            if !def.magnitude().is_finite() || def.magnitude().abs() <= MODELING_TOLERANCE {
                return Err(bad_api(
                    "the magnitude is zero or below the modeling tolerance",
                ));
            }
        }
        VectorDefinitionTypes::VectorVectorDefinitionType => {
            let v = def.vector().unwrap_or(Vector3::ZERO);
            if !finite(v) || v.length() <= MODELING_TOLERANCE {
                return Err(bad_api(
                    "the vector is zero or below the modeling tolerance",
                ));
            }
        }
        VectorDefinitionTypes::UnknownVectorDefinitionType => {
            return Err(bad_api("the vector definition has no type"));
        }
    }
    Ok(())
}

/// The reference-geometry rule of §8.3 checked when a definition-bearing load is
/// created or re-set: force, moment, remote force, remote moment and bearing
/// accept a linear edge or any face; a vertex and a circular edge fail, a body
/// fails; a bearing load with the Angles type and a reference is rejected.
fn check_definition_reference(
    def: &VectorDefinition,
    r: &EntityRef,
    model: u32,
    registry: &EntityRegistry,
    kind: LoadTypes,
) -> Result<(), SimError> {
    if kind == LoadTypes::BearingLoadType
        && def.kind() == VectorDefinitionTypes::AnglesVectorDefinitionType
    {
        return Err(bad_api(
            "a bearing load does not support an Angles definition with a reference",
        ));
    }
    if registry.model_of(r.body) != Some(model) {
        return Err(bad_api(
            "the direction reference does not belong to this simulation model",
        ));
    }
    match r.kind {
        EntityKind::Edge => {
            if registry.curve_of(r) == Some(crate::reference::EdgeCurve::Linear) {
                Ok(())
            } else {
                Err(bad_api(
                    "the direction reference must be a linear edge or a face",
                ))
            }
        }
        EntityKind::Face => Ok(()),
        _ => Err(bad_api(
            "the direction reference must be a linear edge or a face",
        )),
    }
}

/// The English class word of a load kind, used for the port's default load names
/// (the spec does not fix default load names; the word plus a per-collection
/// running number is the port's documented fixture, the same convention as
/// [`crate::error::NOT_IMPLEMENTED_MESSAGE`]) and for error messages.
#[must_use]
pub const fn kind_label(kind: LoadTypes) -> &'static str {
    match kind {
        LoadTypes::UnknownLoadType => "Load",
        LoadTypes::PressureLoadType => "Pressure",
        LoadTypes::HydrostaticPressureLoadType => "HydrostaticPressure",
        LoadTypes::ForceLoadType => "Force",
        LoadTypes::MomentLoadType => "Moment",
        LoadTypes::BearingLoadType => "Bearing",
        LoadTypes::FlowRateLoadType => "FlowRate",
        LoadTypes::FlowVelocityLoadType => "FlowVelocity",
        LoadTypes::FanAttributeLoadType => "FanAttribute",
        LoadTypes::HeatSinkLoadType => "HeatSink",
        LoadTypes::GravityLoadType => "Gravity",
        LoadTypes::LinearGlobalLoadType => "LinearGlobal",
        LoadTypes::AngularGlobalLoadType => "AngularGlobal",
        LoadTypes::AppliedTemperatureLoadType => "AppliedTemperature",
        LoadTypes::ThermalConvectionLoadType => "ThermalConvection",
        LoadTypes::RadiationLoadType => "Radiation",
        LoadTypes::ThermalInternalHeatLoadType => "ThermalInternalHeat",
        LoadTypes::ThermalSurfaceHeatLoadType => "ThermalSurfaceHeat",
    }
}

/// A created load (§8.4): one struct carrying the `LoadTypes` discriminator and
/// the per-kind properties, so a document round-trip can restore any of the
/// subclasses.
///
/// Loads are simulation-product objects: they reference design B-Rep through
/// entity-tracking references and are not design-timeline features. They are
/// saved with the study and their references go through entity tracking (§8.4).
#[derive(Debug, Clone, PartialEq)]
pub struct Load {
    pub(crate) name: String,
    pub(crate) kind: LoadTypes,
    pub(crate) entities: Vec<EntityRef>,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
    /// `PressureLoad.pressure` (kg/(cm*s^2)); the scalar `value` of the input.
    pub(crate) value: f64,
    /// The direction definition (force, moment, bearing, fan flow rate, heat
    /// sink) and the direction reference carrier of a gravity / linear global
    /// load.
    pub(crate) definition: Option<VectorDefinition>,
    /// `remotePosition` (cm): set marks a force or moment remote (U-19).
    pub(crate) remote_position: Option<Vector3>,
    /// `isLoadPerEntity`: true applies the magnitude to each target, false
    /// applies it once as a single aggregate over all targets; how an aggregate
    /// is distributed is not documented (diff-test). It does not apply to remote
    /// forces and moments.
    pub(crate) is_load_per_entity: bool,
    /// `GravityLoad.acceleration` / `LinearGlobalLoad.acceleration` (cm/s^2).
    pub(crate) acceleration: Option<Vector3>,
    /// `AngularGlobalLoad` properties.
    pub(crate) direction_mode: AngularGlobalDirectionModes,
    pub(crate) angular_velocity: Option<Vector3>,
    pub(crate) angular_acceleration: Option<Vector3>,
    pub(crate) axis_location: Option<Vector3>,
    pub(crate) location_reference: Option<EntityRef>,
    pub(crate) direction_reference: Option<EntityRef>,
    /// `AppliedTemperatureLoad.temperature` (K).
    pub(crate) temperature: Option<f64>,
    /// `ThermalConvectionLoad`: coefficient (> 0) and ambient (K).
    pub(crate) convection_coefficient: Option<f64>,
    pub(crate) ambient_temperature: Option<f64>,
    /// Hidden thermal classes: emissivity, heat power and the per-unit flags.
    pub(crate) emissivity: Option<f64>,
    pub(crate) heat_power: Option<f64>,
    pub(crate) is_per_unit_volume: bool,
    pub(crate) is_per_unit_area: bool,
    /// `FanAttributeLoad.isSimplify` / `HeatSinkLoad.isSimplify`.
    pub(crate) is_simplify: bool,
}

impl Load {
    /// The load kind.
    #[must_use]
    pub const fn kind(&self) -> LoadTypes {
        self.kind
    }

    /// `name`: renames are read back verbatim (no collision handling on a load
    /// rename, §8.4).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `name` set: an empty name fails with code 3; a non-empty name renames
    /// verbatim.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the load name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `entities`: the referenced geometry.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set: replaces the targets and keeps every other property;
    /// unsupported or mixed entity kinds are rejected (§8.4). The per-kind
    /// acceptance rules and the empty-list rule are the same as at `add`
    /// (hydrostatic pressure: other faces, an empty list and edges fail).
    pub fn set_entities(
        &mut self,
        entities: Vec<EntityRef>,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        check_entities_for_kind(self.kind, &entities, model, registry)?;
        self.entities = entities;
        Ok(true)
    }

    /// `isSuppressed`: a suppressed load is left out of solving and reports
    /// `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; returns false if suppression is unsupported. No load
    /// kind is documented as unsupported for suppression, so the port returns
    /// true (the gravity single-activation rule is a study-level pre-check, §5.5).
    pub fn set_suppressed(&mut self, suppressed: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.suppressed = suppressed;
        Ok(true)
    }

    /// `isVisible`: also hidden whenever the parent (the load case) is hidden.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// The effective visibility given the parent load case's visibility.
    #[must_use]
    pub const fn is_visible_in(&self, parent_visible: bool) -> bool {
        self.visible && parent_visible
    }

    /// `isVisible` set; also hidden whenever the parent is hidden.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// Whether this load is a remote force or moment: a force or moment created
    /// with a remote position (U-19).
    #[must_use]
    pub fn is_remote(&self) -> bool {
        (self.kind == LoadTypes::ForceLoadType || self.kind == LoadTypes::MomentLoadType)
            && self.remote_position.is_some()
    }

    /// `deleteMe()`: **some load types cannot be deleted and return false** — the
    /// gravity load refuses deletion (test `LoadsDelete`, U-21); force, pressure,
    /// remote force, remote moment, hydrostatic pressure and the other created
    /// loads can be deleted, after which `itemByName` no longer finds them and
    /// undo restores them with the same type. Calling it again on an
    /// already-deleted load raises code 4; every setter on a deleted load fails
    /// code 4.
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        if self.deleted {
            return Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the load has been deleted",
            ));
        }
        if self.kind == LoadTypes::GravityLoadType {
            return Ok(false);
        }
        self.deleted = true;
        Ok(true)
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the load has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// `healthStatus` (§1.2, §24): suppressed → `ExcludedHealthStatus`; otherwise
    /// the re-resolution of the load's references — its entities and, for an
    /// angular load, its location and direction references.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> crate::enums::HealthStatuses {
        let mut refs: Vec<EntityRef> = self.entities.clone();
        if let Some(r) = self.location_reference {
            refs.push(r);
        }
        if let Some(r) = self.direction_reference {
            refs.push(r);
        }
        crate::reference::object_health(&refs, registry, self.suppressed)
    }

    /// Whether the API object is still alive (§8: any call on a deleted load
    /// fails with code 4).
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    // -- kind-specific property getters (§8.4) ------------------------------

    /// `PressureLoad.pressure` (kg/(cm*s^2)); also the hydrostatic pressure.
    #[must_use]
    pub const fn pressure(&self) -> f64 {
        self.value
    }

    /// `ForceLoad.force` / `MomentLoad.moment` / `BearingLoad.force`: the
    /// direction definition.
    #[must_use]
    pub const fn definition(&self) -> Option<&VectorDefinition> {
        self.definition.as_ref()
    }

    /// `ForceLoad.remotePosition` / `MomentLoad.remotePosition` (cm).
    #[must_use]
    pub const fn remote_position(&self) -> Option<Vector3> {
        self.remote_position
    }

    /// `isLoadPerEntity`.
    #[must_use]
    pub const fn is_load_per_entity(&self) -> bool {
        self.is_load_per_entity
    }

    /// `GravityLoad.acceleration` / `LinearGlobalLoad.acceleration` (cm/s^2).
    #[must_use]
    pub const fn acceleration(&self) -> Option<Vector3> {
        self.acceleration
    }

    /// `AngularGlobalLoad.directionMode`.
    #[must_use]
    pub const fn direction_mode(&self) -> AngularGlobalDirectionModes {
        self.direction_mode
    }

    /// `AngularGlobalLoad.angularVelocity` (rad/s).
    #[must_use]
    pub const fn angular_velocity(&self) -> Option<Vector3> {
        self.angular_velocity
    }

    /// `AngularGlobalLoad.angularAcceleration` (rad/s^2).
    #[must_use]
    pub const fn angular_acceleration(&self) -> Option<Vector3> {
        self.angular_acceleration
    }

    /// `AngularGlobalLoad.axisLocation` (cm).
    #[must_use]
    pub const fn axis_location(&self) -> Option<Vector3> {
        self.axis_location
    }

    /// `AngularGlobalLoad.locationReference`; clearing to null is not supported.
    #[must_use]
    pub const fn location_reference(&self) -> Option<EntityRef> {
        self.location_reference
    }

    /// `AngularGlobalLoad.directionReference`.
    #[must_use]
    pub const fn direction_reference(&self) -> Option<EntityRef> {
        self.direction_reference
    }

    /// `AppliedTemperatureLoad.temperature` (K, >= 0).
    #[must_use]
    pub const fn temperature(&self) -> Option<f64> {
        self.temperature
    }

    /// `ThermalConvectionLoad.convectionCoefficient` (> 0).
    #[must_use]
    pub const fn convection_coefficient(&self) -> Option<f64> {
        self.convection_coefficient
    }

    /// The ambient temperature (K, >= 0) of the convection, radiation and the
    /// hidden thermal classes.
    #[must_use]
    pub const fn ambient_temperature(&self) -> Option<f64> {
        self.ambient_temperature
    }

    /// `RadiationLoad.emissivity` (dimensionless; no range applies through the
    /// API, U-2).
    #[must_use]
    pub const fn emissivity(&self) -> Option<f64> {
        self.emissivity
    }

    /// `heatPower` of the hidden internal-heat and surface-heat classes.
    #[must_use]
    pub const fn heat_power(&self) -> Option<f64> {
        self.heat_power
    }

    /// `isPerUnitVolume` (internal heat).
    #[must_use]
    pub const fn is_per_unit_volume(&self) -> bool {
        self.is_per_unit_volume
    }

    /// `isPerUnitArea` (surface heat).
    #[must_use]
    pub const fn is_per_unit_area(&self) -> bool {
        self.is_per_unit_area
    }

    /// `isSimplify` (fan attribute and heat sink).
    #[must_use]
    pub const fn is_simplify(&self) -> bool {
        self.is_simplify
    }

    fn require_kind(&self, allowed: &[LoadTypes], member: &str) -> Result<(), SimError> {
        if allowed.contains(&self.kind) {
            Ok(())
        } else {
            Err(bad_api(format!(
                "{member} is not supported on a {} load",
                kind_label(self.kind)
            )))
        }
    }

    // -- kind-specific property setters (§8.4) ------------------------------

    /// `PressureLoad.pressure` (and the hydrostatic pressure): 0.0 and NaN fail
    /// with code 3; the value is otherwise unrestricted in sign (a positive value
    /// pushes into the face against its outward normal, U-18 for solid bodies).
    /// Infinite values are refused with the non-finite values.
    pub fn set_pressure(&mut self, pressure: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[
                LoadTypes::PressureLoadType,
                LoadTypes::HydrostaticPressureLoadType,
            ],
            "pressure",
        )?;
        if !pressure.is_finite() || pressure == 0.0 {
            return Err(bad_api(
                "the pressure must be finite and non-zero; the sign is unrestricted",
            ));
        }
        self.value = pressure;
        Ok(true)
    }

    /// `ForceLoad.force` / `BearingLoad.force`: the direction definition. The
    /// definition rules of §8.3 apply (zero magnitude, zero vector and
    /// sub-tolerance magnitudes fail; the reference must be a linear edge or any
    /// face; a bearing load rejects an Angles definition with a reference). A
    /// remote force is exempt from the generative Normal-type target check
    /// (out of scope).
    pub fn set_force(
        &mut self,
        def: VectorDefinition,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[LoadTypes::ForceLoadType, LoadTypes::BearingLoadType],
            "force",
        )?;
        validate_definition(&def)?;
        if let Some(r) = def.reference() {
            check_definition_reference(&def, &r, model, registry, self.kind)?;
        }
        self.definition = Some(def);
        Ok(true)
    }

    /// `MomentLoad.moment`: the direction definition, with the same rules as
    /// `set_force`.
    pub fn set_moment(
        &mut self,
        def: VectorDefinition,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::MomentLoadType], "moment")?;
        validate_definition(&def)?;
        if let Some(r) = def.reference() {
            check_definition_reference(&def, &r, model, registry, self.kind)?;
        }
        self.definition = Some(def);
        Ok(true)
    }

    /// `ForceLoad.remotePosition` / `MomentLoad.remotePosition` (cm): a remote
    /// load's position can be changed; converting a non-remote moment to remote
    /// fails with code 3 and so does setting a position on a non-remote force
    /// (test `RemoteForceLoad`). Null and non-finite positions fail.
    pub fn set_remote_position(&mut self, v: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[LoadTypes::ForceLoadType, LoadTypes::MomentLoadType],
            "remotePosition",
        )?;
        if !finite(v) {
            return Err(bad_api("the remote position is not finite"));
        }
        if self.remote_position.is_none() {
            return Err(bad_api(
                "converting a non-remote force or moment to remote is not supported",
            ));
        }
        self.remote_position = Some(v);
        Ok(true)
    }

    /// `isLoadPerEntity`: `true` applies the magnitude to each target, `false`
    /// applies it once as a single aggregate over all targets (how it is
    /// distributed is not documented; diff-test). `true` fails on remote forces
    /// and moments.
    pub fn set_is_load_per_entity(&mut self, per_entity: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[
                LoadTypes::ForceLoadType,
                LoadTypes::MomentLoadType,
                LoadTypes::BearingLoadType,
            ],
            "isLoadPerEntity",
        )?;
        if per_entity && self.is_remote() {
            return Err(bad_api(
                "isLoadPerEntity does not apply to remote forces and moments",
            ));
        }
        self.is_load_per_entity = per_entity;
        Ok(true)
    }

    /// `GravityLoad.acceleration` / `LinearGlobalLoad.acceleration` (cm/s^2):
    /// the zero acceleration vector fails.
    pub fn set_acceleration(&mut self, v: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[LoadTypes::GravityLoadType, LoadTypes::LinearGlobalLoadType],
            "acceleration",
        )?;
        if !finite(v) || v.length() <= MODELING_TOLERANCE {
            return Err(bad_api("the acceleration must be finite and non-zero"));
        }
        self.acceleration = Some(v);
        Ok(true)
    }

    /// `FanAttributeLoad.flowRate`: the direction definition, with the §8.3
    /// value rules.
    pub fn set_flow_rate(
        &mut self,
        def: VectorDefinition,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::FanAttributeLoadType], "flowRate")?;
        validate_definition(&def)?;
        if let Some(r) = def.reference() {
            check_reference_ownership(&r, model, registry)?;
        }
        self.definition = Some(def);
        Ok(true)
    }

    /// `HeatSinkLoad.heatSink`: the direction definition, with the §8.3 value
    /// rules.
    pub fn set_heat_sink(
        &mut self,
        def: VectorDefinition,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::HeatSinkLoadType], "heatSink")?;
        validate_definition(&def)?;
        if let Some(r) = def.reference() {
            check_reference_ownership(&r, model, registry)?;
        }
        self.definition = Some(def);
        Ok(true)
    }

    /// `AppliedTemperatureLoad.temperature` (K): finite and >= 0 (0 accepted,
    /// -1 and -1000 rejected).
    pub fn set_temperature(&mut self, t: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AppliedTemperatureLoadType], "temperature")?;
        if !t.is_finite() || t < 0.0 {
            return Err(bad_api("the temperature must be finite and >= 0 K"));
        }
        self.temperature = Some(t);
        Ok(true)
    }

    /// `ThermalConvectionLoad.convectionCoefficient`: finite and > 0.
    pub fn set_convection_coefficient(&mut self, c: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[LoadTypes::ThermalConvectionLoadType],
            "convectionCoefficient",
        )?;
        if !c.is_finite() || c <= 0.0 {
            return Err(bad_api("the convection coefficient must be finite and > 0"));
        }
        self.convection_coefficient = Some(c);
        Ok(true)
    }

    /// The ambient temperature (K): finite and >= 0 for the convection load. The
    /// radiation class has no range through the API (U-2), so its ambient
    /// temperature is stored verbatim.
    pub fn set_ambient_temperature(&mut self, t: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[
                LoadTypes::ThermalConvectionLoadType,
                LoadTypes::RadiationLoadType,
            ],
            "ambientTemperature",
        )?;
        if self.kind == LoadTypes::ThermalConvectionLoadType && (!t.is_finite() || t < 0.0) {
            return Err(bad_api("the ambient temperature must be finite and >= 0 K"));
        }
        self.ambient_temperature = Some(t);
        Ok(true)
    }

    /// `RadiationLoad.emissivity`: no range applies through the API (U-2), the
    /// value is stored verbatim.
    pub fn set_emissivity(&mut self, e: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::RadiationLoadType], "emissivity")?;
        self.emissivity = Some(e);
        Ok(true)
    }

    /// `heatPower` of the hidden internal-heat and surface-heat classes: §8 fixes
    /// no range on the load object (the "heat loads positive" rule is a study
    /// pre-check, §5.5), the value is stored verbatim.
    pub fn set_heat_power(&mut self, p: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[
                LoadTypes::ThermalInternalHeatLoadType,
                LoadTypes::ThermalSurfaceHeatLoadType,
            ],
            "heatPower",
        )?;
        self.heat_power = Some(p);
        Ok(true)
    }

    /// `isPerUnitVolume` (internal heat).
    pub fn set_is_per_unit_volume(&mut self, per_unit: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::ThermalInternalHeatLoadType], "isPerUnitVolume")?;
        self.is_per_unit_volume = per_unit;
        Ok(true)
    }

    /// `isPerUnitArea` (surface heat).
    pub fn set_is_per_unit_area(&mut self, per_unit: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::ThermalSurfaceHeatLoadType], "isPerUnitArea")?;
        self.is_per_unit_area = per_unit;
        Ok(true)
    }

    /// `isSimplify` (fan attribute and heat sink).
    pub fn set_is_simplify(&mut self, simplify: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(
            &[LoadTypes::FanAttributeLoadType, LoadTypes::HeatSinkLoadType],
            "isSimplify",
        )?;
        self.is_simplify = simplify;
        Ok(true)
    }

    /// `AngularGlobalLoad.directionMode`: switching between axis and vector, or
    /// from normal to axis or vector, is supported; each switch checks that the
    /// references fit the target mode. **Switching to normal by setting
    /// `directionMode` is not supported and returns false** (set
    /// `directionReference` instead, which stores the reference and puts the
    /// load in normal mode in one edit).
    pub fn set_direction_mode(
        &mut self,
        mode: AngularGlobalDirectionModes,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "directionMode")?;
        if mode == AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode {
            return Err(bad_api("the direction mode is unknown"));
        }
        if mode == AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode {
            return Ok(false);
        }
        let location = self
            .location_reference
            .ok_or_else(|| bad_api("the location reference is required in every mode"))?;
        check_location_reference(&location, mode, model, registry)?;
        self.direction_mode = mode;
        Ok(true)
    }

    /// `angularVelocity` (rad/s): at least one of velocity and acceleration is
    /// required and a given one must be non-zero; clearing it is allowed only
    /// while the acceleration is set.
    pub fn set_angular_velocity(&mut self, v: Option<Vector3>) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "angularVelocity")?;
        match v {
            None => {
                if self.angular_acceleration.is_none() {
                    return Err(bad_api(
                        "at least one of angular velocity and angular acceleration is required",
                    ));
                }
                self.angular_velocity = None;
                Ok(true)
            }
            Some(v) => {
                if !finite(v) || v.length() <= MODELING_TOLERANCE {
                    return Err(bad_api("the angular velocity must be finite and non-zero"));
                }
                self.angular_velocity = Some(v);
                Ok(true)
            }
        }
    }

    /// `angularAcceleration` (rad/s^2): the same rule as `angularVelocity`; the
    /// two may have independent signs.
    pub fn set_angular_acceleration(&mut self, v: Option<Vector3>) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "angularAcceleration")?;
        match v {
            None => {
                if self.angular_velocity.is_none() {
                    return Err(bad_api(
                        "at least one of angular velocity and angular acceleration is required",
                    ));
                }
                self.angular_acceleration = None;
                Ok(true)
            }
            Some(v) => {
                if !finite(v) || v.length() <= MODELING_TOLERANCE {
                    return Err(bad_api(
                        "the angular acceleration must be finite and non-zero",
                    ));
                }
                self.angular_acceleration = Some(v);
                Ok(true)
            }
        }
    }

    /// `axisLocation` (cm): required, cannot be cleared; non-finite positions
    /// fail.
    pub fn set_axis_location(&mut self, v: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "axisLocation")?;
        if !finite(v) {
            return Err(bad_api("the axis location is not finite"));
        }
        self.axis_location = Some(v);
        Ok(true)
    }

    /// `locationReference`: required in every mode and cannot be cleared to
    /// null. The setter stores the reference (ownership checked) verbatim; the
    /// geometry must fit the load's mode at `add` and when `directionMode`
    /// switches (Axis: a linear edge or a cylindrical face; Normal and Vector:
    /// a vertex, a linear or circular edge, or a planar face).
    pub fn set_location_reference(
        &mut self,
        r: EntityRef,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "locationReference")?;
        check_reference_ownership(&r, model, registry)?;
        self.location_reference = Some(r);
        Ok(true)
    }

    /// `directionReference`: only allowed (and then required) in Normal mode.
    /// Setting it stores the reference **and puts the load in normal mode**; in
    /// normal mode it only updates the reference. Setting it to null clears it
    /// and is allowed only when the mode is not normal. Accepted geometry: a
    /// planar face or a body with one or more planar faces; a non-planar face is
    /// rejected.
    pub fn set_direction_reference(
        &mut self,
        r: Option<EntityRef>,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.require_kind(&[LoadTypes::AngularGlobalLoadType], "directionReference")?;
        match r {
            None => {
                if self.direction_mode
                    == AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode
                {
                    return Err(bad_api(
                        "the direction reference cannot be cleared in normal mode",
                    ));
                }
                self.direction_reference = None;
                Ok(true)
            }
            Some(r) => {
                check_direction_reference(&r, model, registry)?;
                self.direction_reference = Some(r);
                self.direction_mode = AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode;
                Ok(true)
            }
        }
    }
}

/// The per-kind entity acceptance rules of §8.1, shared by `add` and the
/// `entities` setter: the accepted entity kinds, the single-kind rule and the
/// empty-list rule (every kind that accepts entities requires at least one;
/// gravity and linear global accept none). A load case as an entity is
/// unrepresentable: `EntityKind` has no load-case member.
fn check_entities_for_kind(
    kind: LoadTypes,
    entities: &[EntityRef],
    model: u32,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    use EntityKind as K;
    let accepts = |k: K| match kind {
        LoadTypes::PressureLoadType | LoadTypes::HydrostaticPressureLoadType => k == K::Face,
        LoadTypes::ForceLoadType | LoadTypes::MomentLoadType => {
            matches!(k, K::Vertex | K::Edge | K::Face)
        }
        LoadTypes::BearingLoadType => k == K::Face,
        LoadTypes::GravityLoadType | LoadTypes::LinearGlobalLoadType => false,
        LoadTypes::AngularGlobalLoadType => matches!(k, K::Face | K::Body),
        LoadTypes::FanAttributeLoadType
        | LoadTypes::HeatSinkLoadType
        | LoadTypes::ThermalInternalHeatLoadType => true,
        LoadTypes::AppliedTemperatureLoadType | LoadTypes::ThermalSurfaceHeatLoadType => {
            matches!(k, K::Vertex | K::Edge | K::Face | K::Body)
        }
        LoadTypes::ThermalConvectionLoadType | LoadTypes::RadiationLoadType => k == K::Face,
        LoadTypes::FlowRateLoadType
        | LoadTypes::FlowVelocityLoadType
        | LoadTypes::UnknownLoadType => false,
    };
    if matches!(
        kind,
        LoadTypes::GravityLoadType | LoadTypes::LinearGlobalLoadType
    ) {
        if !entities.is_empty() {
            return Err(bad_api(
                "gravity and linear global loads take no target entities",
            ));
        }
        return Ok(());
    }
    if entities.is_empty() {
        return Err(bad_api("the load requires at least one entity"));
    }
    for e in entities {
        if !accepts(e.kind) {
            return Err(bad_api(format!(
                "the entity type is not supported for a {} load",
                kind_label(kind)
            )));
        }
        if registry.model_of(e.body) != Some(model) {
            return Err(bad_api(
                "an entity does not belong to this simulation model",
            ));
        }
    }
    let first = entities[0].kind;
    if entities.iter().any(|e| e.kind != first) {
        return Err(bad_api("the entities are of mixed kinds"));
    }
    Ok(())
}

/// The ownership check a direction reference carries: it must belong to this
/// simulation model (§8.3).
fn check_reference_ownership(
    r: &EntityRef,
    model: u32,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    if registry.model_of(r.body) != Some(model) {
        return Err(bad_api(
            "the reference does not belong to this simulation model",
        ));
    }
    Ok(())
}

/// The angular location-reference rule of §8.2: required in every mode; Axis
/// mode accepts a linear edge or a cylindrical face; Normal and Vector modes
/// accept a vertex, a linear or circular edge, or a planar face.
fn check_location_reference(
    r: &EntityRef,
    mode: AngularGlobalDirectionModes,
    model: u32,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    check_reference_ownership(r, model, registry)?;
    let linear_or_circular_edge = |r: &EntityRef| {
        matches!(
            registry.curve_of(r),
            Some(crate::reference::EdgeCurve::Linear) | Some(crate::reference::EdgeCurve::Circular)
        )
    };
    match mode {
        AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode => match r.kind {
            EntityKind::Edge
                if registry.curve_of(r) == Some(crate::reference::EdgeCurve::Linear) =>
            {
                Ok(())
            }
            EntityKind::Face
                if registry.surface_of(r) == Some(crate::reference::FaceSurface::Cylindrical) =>
            {
                Ok(())
            }
            _ => Err(bad_api(
                "an axis-mode location reference must be a linear edge or a cylindrical face",
            )),
        },
        AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode
        | AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode => match r.kind {
            EntityKind::Vertex => Ok(()),
            EntityKind::Edge if linear_or_circular_edge(r) => Ok(()),
            EntityKind::Face
                if registry.surface_of(r) == Some(crate::reference::FaceSurface::Planar) =>
            {
                Ok(())
            }
            _ => Err(bad_api(
                "a normal or vector mode location reference must be a vertex, a linear or circular edge, or a planar face",
            )),
        },
        AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode => {
            Err(bad_api("the direction mode is unknown"))
        }
    }
}

/// The angular direction-reference rule of §8.2 (Normal mode only): a planar
/// face or a body with one or more planar faces; a non-planar face is rejected.
fn check_direction_reference(
    r: &EntityRef,
    model: u32,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    check_reference_ownership(r, model, registry)?;
    match r.kind {
        EntityKind::Face
            if registry.surface_of(r) == Some(crate::reference::FaceSurface::Planar) =>
        {
            Ok(())
        }
        EntityKind::Body if registry.has_planar_face(r.body) => Ok(()),
        _ => Err(bad_api(
            "the direction reference must be a planar face or a body with a planar face",
        )),
    }
}

/// The per-load-case `Loads` collection (§8.1): the input factories, `add`,
/// `item`, `itemByName`, `count` and the collection visibility with the same
/// semantics as `Constraints.isVisible`.
#[derive(Debug, Clone, PartialEq)]
pub struct Loads {
    pub(crate) owner: OwnerId,
    /// The simulation model every entity must belong to.
    pub(crate) model: u32,
    /// The study type: a thermal study refuses structural load inputs.
    pub(crate) study_type: StudyTypes,
    pub(crate) items: Vec<Load>,
    /// Per-kind running counters giving the port's default load names (the spec
    /// does not fix them; documented fixture, see [`kind_label`]); keyed by the
    /// kind's ordinal.
    pub(crate) name_counters: BTreeMap<u32, u32>,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
}

/// Whether the kind is a structural load (the thermal-study rejection rule).
fn is_structural(kind: LoadTypes) -> bool {
    matches!(
        kind,
        LoadTypes::PressureLoadType
            | LoadTypes::HydrostaticPressureLoadType
            | LoadTypes::ForceLoadType
            | LoadTypes::MomentLoadType
            | LoadTypes::BearingLoadType
            | LoadTypes::GravityLoadType
            | LoadTypes::LinearGlobalLoadType
            | LoadTypes::AngularGlobalLoadType
    )
}

impl Loads {
    /// A collection over a load case's model and study; `owner` stamps the
    /// inputs the factories create.
    #[must_use]
    pub const fn new(owner: OwnerId, model: u32, study_type: StudyTypes) -> Self {
        Self {
            owner,
            model,
            study_type,
            items: Vec::new(),
            name_counters: BTreeMap::new(),
            visible: true,
            deleted: false,
        }
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the load collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// The live (not deleted) loads; `item`, `itemByName` and `count` see only
    /// these — a deleted load is no longer found (§8.4 `LoadsDelete`).
    fn live(&self) -> impl Iterator<Item = &Load> {
        self.items.iter().filter(|l| !l.deleted)
    }

    /// `item(index)`: out of range fails with code 3.
    pub fn item(&self, index: usize) -> Result<&Load, SimError> {
        self.not_deleted()?;
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: case-sensitive, first match; null without an error
    /// when not found; an empty name fails with code 3 (the shared name rule of
    /// §1.2).
    pub fn item_by_name(&self, name: &str) -> Result<Option<&Load>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(self.live().find(|l| l.name() == name))
    }

    /// `count`: the number of live loads.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().count()
    }

    /// The stored loads including deleted ones (the persistence view).
    #[must_use]
    pub fn items(&self) -> &[Load] {
        &self.items
    }

    /// The stored loads including deleted ones, mutably (edit access).
    pub fn items_mut(&mut self) -> &mut [Load] {
        &mut self.items
    }

    /// `isVisible`: collection visibility, the same semantics as
    /// `Constraints.isVisible`.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// Hiding it hides all loads; showing it restores each load's own flag.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// Marks the collection deleted (its load case was deleted); the stored
    /// loads stay for the undo restore, but every member fails with code 4.
    pub fn mark_deleted(&mut self) {
        self.deleted = true;
    }

    /// Empties the collection (its load case re-initialised after the last load
    /// case was deleted, §5.3).
    pub fn clear(&mut self) {
        self.items.clear();
        self.name_counters.clear();
    }

    /// Marks the collection deleted: every member fails with code 4 afterwards
    /// (§5.1: any call on a deleted study's children fails with code 4).
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    /// The next default name of a kind: the kind's class word followed by the
    /// collection's running number for that kind. The spec does not fix default
    /// load names; this is the port's documented fixture (see [`kind_label`]).
    fn next_default_name(&mut self, kind: LoadTypes) -> String {
        let counter = self.name_counters.entry(kind as u32).or_insert(0);
        *counter += 1;
        format!("{}{counter}", kind_label(kind))
    }

    // -- the input factories (§8.1) ------------------------------------------

    /// `createPressureLoadInput(entities, pressure)`: faces only; pressure in
    /// kg/(cm*s^2) (1.0 = 100 Pa), positive means into the face against its
    /// outward normal (solid bodies, U-18).
    #[must_use]
    pub fn create_pressure_load_input(
        &self,
        entities: Vec<EntityRef>,
        pressure: f64,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| e.kind == EntityKind::Face) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::PressureLoadType, self.owner);
        input.set_entities(entities);
        input.set_value(pressure);
        Some(input)
    }

    /// `createForceLoadInput(entities, force)`: vertices, edges or faces; faces
    /// only for a remote force (checked at `add` when the remote position is
    /// known); force in kg*cm/s^2.
    #[must_use]
    pub fn create_force_load_input(
        &self,
        entities: Vec<EntityRef>,
        force: VectorDefinition,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| {
            matches!(
                e.kind,
                EntityKind::Vertex | EntityKind::Edge | EntityKind::Face
            )
        }) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::ForceLoadType, self.owner);
        input.set_entities(entities);
        input.set_vector_definition(Some(force));
        Some(input)
    }

    /// `createMomentLoadInput(entities, moment)`: faces (moment and remote
    /// moment); moment in kg*cm^2/s^2.
    #[must_use]
    pub fn create_moment_load_input(
        &self,
        entities: Vec<EntityRef>,
        moment: VectorDefinition,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| e.kind == EntityKind::Face) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::MomentLoadType, self.owner);
        input.set_entities(entities);
        input.set_vector_definition(Some(moment));
        Some(input)
    }

    /// `createBearingLoadInput(entities, force)`: cylindrical faces only (the
    /// cylindrical check needs the registry and runs at `add`); force in
    /// kg*cm/s^2.
    #[must_use]
    pub fn create_bearing_load_input(
        &self,
        entities: Vec<EntityRef>,
        force: VectorDefinition,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| e.kind == EntityKind::Face) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::BearingLoadType, self.owner);
        input.set_entities(entities);
        input.set_vector_definition(Some(force));
        Some(input)
    }

    /// `createGravityLoadInput(gravityAcceleration)`: a body load per unit mass;
    /// acceleration in cm/s^2, non-finite components are refused (`None`); the
    /// zero acceleration fails at `add`.
    #[must_use]
    pub fn create_gravity_load_input(&self, acceleration: Vector3) -> Option<LoadInput> {
        if !finite(acceleration) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::GravityLoadType, self.owner);
        input.acceleration = Some(acceleration);
        Some(input)
    }

    /// `createLinearGlobalLoadInput(linearAcceleration)`: acceleration in
    /// cm/s^2; the same rules as gravity, and only one linear global load per
    /// load case (`SimBodyLoadAlreadyExists`).
    #[must_use]
    pub fn create_linear_global_load_input(&self, acceleration: Vector3) -> Option<LoadInput> {
        if !finite(acceleration) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::LinearGlobalLoadType, self.owner);
        input.acceleration = Some(acceleration);
        Some(input)
    }

    /// `createAngularGlobalLoadInput(entities, directionMode, axisLocation,
    /// locationReference = null, angularAcceleration = null, angularVelocity =
    /// null)`: target faces or bodies; rad/s^2 and rad/s. **If both vectors are
    /// null the input is not created** (`None`).
    #[must_use]
    pub fn create_angular_global_load_input(
        &self,
        entities: Vec<EntityRef>,
        direction_mode: AngularGlobalDirectionModes,
        axis_location: Vector3,
        location_reference: Option<EntityRef>,
        angular_acceleration: Option<Vector3>,
        angular_velocity: Option<Vector3>,
    ) -> Option<LoadInput> {
        if angular_acceleration.is_none() && angular_velocity.is_none() {
            return None;
        }
        if !entities
            .iter()
            .all(|e| matches!(e.kind, EntityKind::Face | EntityKind::Body))
        {
            return None;
        }
        if !finite(axis_location)
            || angular_acceleration.is_some_and(|v| !finite(v))
            || angular_velocity.is_some_and(|v| !finite(v))
        {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::AngularGlobalLoadType, self.owner);
        input.set_entities(entities);
        input.set_direction_mode(direction_mode);
        input.set_axis_location(Some(axis_location));
        input.set_location_reference(location_reference);
        input.set_angular_acceleration(angular_acceleration);
        input.set_angular_velocity(angular_velocity);
        Some(input)
    }

    /// `createFanAttributeInput(entities, flowRate)` (hidden): bodies; other
    /// selections resolve to their owning body at `add`; flow rate in
    /// kg*cm/s^2 as a `VectorDefinition`.
    #[must_use]
    pub fn create_fan_attribute_input(
        &self,
        entities: Vec<EntityRef>,
        flow_rate: VectorDefinition,
    ) -> Option<LoadInput> {
        let mut input = LoadInput::new(LoadTypes::FanAttributeLoadType, self.owner);
        input.set_entities(entities);
        input.set_vector_definition(Some(flow_rate));
        Some(input)
    }

    /// `createHeatSinkInput(entities)` (hidden): bodies; other selections resolve
    /// to their owning body at `add`.
    #[must_use]
    pub fn create_heat_sink_input(&self, entities: Vec<EntityRef>) -> Option<LoadInput> {
        let mut input = LoadInput::new(LoadTypes::HeatSinkLoadType, self.owner);
        input.set_entities(entities);
        Some(input)
    }

    /// `createAppliedTemperatureLoadInput(entities, temperature)`: vertices,
    /// edges, faces or bodies; temperature in K, >= 0 (0 accepted; the range
    /// rules run at `add` and on the load).
    #[must_use]
    pub fn create_applied_temperature_load_input(
        &self,
        entities: Vec<EntityRef>,
        temperature: f64,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| {
            matches!(
                e.kind,
                EntityKind::Vertex | EntityKind::Edge | EntityKind::Face | EntityKind::Body
            )
        }) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::AppliedTemperatureLoadType, self.owner);
        input.set_entities(entities);
        input.set_temperature(temperature);
        Some(input)
    }

    /// `createThermalConvectionLoadInput(entities, convectionCoefficient,
    /// ambientTemperature)`: faces; coefficient > 0 (kg/(s^3*K)); ambient
    /// temperature in K, >= 0 (the range rules run at `add` and on the load).
    #[must_use]
    pub fn create_thermal_convection_load_input(
        &self,
        entities: Vec<EntityRef>,
        convection_coefficient: f64,
        ambient_temperature: f64,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| e.kind == EntityKind::Face) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::ThermalConvectionLoadType, self.owner);
        input.set_entities(entities);
        input.set_convection_coefficient(convection_coefficient);
        input.set_ambient_temperature(ambient_temperature);
        Some(input)
    }

    /// `createThermalRadiationLoadInput(entities, emissivity,
    /// ambientTemperature)` (hidden): **the factory always fails with code 5**
    /// (declared but not implemented, U-2), so no input is ever created and no
    /// range applies through the API.
    pub fn create_thermal_radiation_load_input(
        &self,
        _entities: Vec<EntityRef>,
        _emissivity: f64,
        _ambient_temperature: f64,
    ) -> Result<LoadInput, SimError> {
        Err(radiation_factory_error())
    }

    /// `createThermalInternalHeatLoadInput(entities, heatPower,
    /// isPerUnitVolume)` (hidden): bodies; others resolve to their body at
    /// `add`; power in kg*cm^2/s^3 or per volume.
    #[must_use]
    pub fn create_thermal_internal_heat_load_input(
        &self,
        entities: Vec<EntityRef>,
        heat_power: f64,
        is_per_unit_volume: bool,
    ) -> Option<LoadInput> {
        let mut input = LoadInput::new(LoadTypes::ThermalInternalHeatLoadType, self.owner);
        input.set_entities(entities);
        input.set_heat_power(heat_power);
        input.set_is_per_unit_volume(is_per_unit_volume);
        Some(input)
    }

    /// `createThermalSurfaceHeatLoadInput(entities, heatPower, isPerUnitArea)`
    /// (hidden): vertices, edges or faces; power or power per area.
    #[must_use]
    pub fn create_thermal_surface_heat_load_input(
        &self,
        entities: Vec<EntityRef>,
        heat_power: f64,
        is_per_unit_area: bool,
    ) -> Option<LoadInput> {
        if !entities.iter().all(|e| {
            matches!(
                e.kind,
                EntityKind::Vertex | EntityKind::Edge | EntityKind::Face
            )
        }) {
            return None;
        }
        let mut input = LoadInput::new(LoadTypes::ThermalSurfaceHeatLoadType, self.owner);
        input.set_entities(entities);
        input.set_heat_power(heat_power);
        input.set_is_per_unit_area(is_per_unit_area);
        Some(input)
    }

    // -- add ------------------------------------------------------------------

    /// `add(input)`: validates every §8.1 rule and returns the new load.
    ///
    /// # Errors
    /// Code 3 for: a null or foreign input; a structural input on a thermal
    /// study; entities outside this model, of an unsupported type for the kind
    /// or of mixed kinds; a wrong value for the kind (pressure 0.0/NaN, zero
    /// force/moment, zero acceleration, thermal ranges); an invalid
    /// `VectorDefinition` reference (§8.3); a non-coaxial bearing pair; a second
    /// linear global load in the same load case
    /// (`SimBodyLoadAlreadyExists`); and every angular global rule (§8.1/§8.2).
    pub fn add(
        &mut self,
        input: Option<&LoadInput>,
        registry: &EntityRegistry,
    ) -> Result<&Load, SimError> {
        self.not_deleted()?;
        let Some(input) = input else {
            return Err(bad_api("the load input is null"));
        };
        if input.owner != self.owner {
            return Err(bad_api("the load input was created for a different study"));
        }
        let kind = input.kind;
        if self.study_type == StudyTypes::ThermalStudyType && is_structural(kind) {
            return Err(bad_api(
                "a structural load input is not supported on a thermal study",
            ));
        }
        let entities = input.entities().to_vec();
        check_entities_for_kind(kind, &entities, self.model, registry)?;
        // A remote force and moment are created on faces.
        if matches!(kind, LoadTypes::ForceLoadType | LoadTypes::MomentLoadType)
            && input.remote_position().is_some()
            && entities.iter().any(|e| e.kind != EntityKind::Face)
        {
            return Err(bad_api("a remote force or moment is created on faces"));
        }
        match kind {
            LoadTypes::PressureLoadType | LoadTypes::HydrostaticPressureLoadType => {
                if !input.value().is_finite() || input.value() == 0.0 {
                    return Err(bad_api(
                        "the pressure must be finite and non-zero; the sign is unrestricted",
                    ));
                }
            }
            LoadTypes::ForceLoadType | LoadTypes::MomentLoadType | LoadTypes::BearingLoadType => {
                let def = input
                    .vector_definition()
                    .ok_or_else(|| bad_api("the load requires a direction definition"))?;
                validate_definition(def)?;
                if let Some(r) = def.reference() {
                    check_definition_reference(def, &r, self.model, registry, kind)?;
                }
                if kind == LoadTypes::BearingLoadType {
                    check_bearing_faces(&entities, registry)?;
                }
            }
            LoadTypes::GravityLoadType | LoadTypes::LinearGlobalLoadType => {
                let accel = input
                    .acceleration()
                    .ok_or_else(|| bad_api("the load requires an acceleration"))?;
                if !finite(accel) || accel.length() <= MODELING_TOLERANCE {
                    return Err(bad_api("the acceleration must be finite and non-zero"));
                }
                if let Some(def) = input.vector_definition()
                    && let Some(r) = def.reference()
                {
                    check_global_reference(&r, kind == LoadTypes::LinearGlobalLoadType, registry)?;
                }
            }
            LoadTypes::AngularGlobalLoadType => {
                check_angular_input(input, self.model, registry)?;
            }
            LoadTypes::AppliedTemperatureLoadType => {
                let t = input
                    .temperature()
                    .ok_or_else(|| bad_api("the load requires a temperature"))?;
                if !t.is_finite() || t < 0.0 {
                    return Err(bad_api("the temperature must be finite and >= 0 K"));
                }
            }
            LoadTypes::ThermalConvectionLoadType => {
                let c = input
                    .convection_coefficient()
                    .ok_or_else(|| bad_api("the load requires a convection coefficient"))?;
                if !c.is_finite() || c <= 0.0 {
                    return Err(bad_api("the convection coefficient must be finite and > 0"));
                }
                let ambient = input
                    .ambient_temperature()
                    .ok_or_else(|| bad_api("the load requires an ambient temperature"))?;
                if !ambient.is_finite() || ambient < 0.0 {
                    return Err(bad_api("the ambient temperature must be finite and >= 0 K"));
                }
            }
            LoadTypes::FanAttributeLoadType => {
                let def = input
                    .vector_definition()
                    .ok_or_else(|| bad_api("the load requires a flow rate"))?;
                validate_definition(def)?;
            }
            // Radiation never reaches add (the factory always fails, U-2); the
            // hidden heat classes store their power verbatim (§8 fixes no range
            // on the load object).
            LoadTypes::RadiationLoadType
            | LoadTypes::ThermalInternalHeatLoadType
            | LoadTypes::ThermalSurfaceHeatLoadType
            | LoadTypes::HeatSinkLoadType => {}
            LoadTypes::FlowRateLoadType
            | LoadTypes::FlowVelocityLoadType
            | LoadTypes::UnknownLoadType => {
                return Err(bad_api("the load kind has no API class"));
            }
        }
        // Only one linear global load per load case (SimBodyLoadAlreadyExists);
        // another load case may hold its own.
        if kind == LoadTypes::LinearGlobalLoadType
            && self
                .live()
                .any(|l| l.kind() == LoadTypes::LinearGlobalLoadType)
        {
            return Err(bad_api(
                "a linear global load already exists in this load case",
            ));
        }
        // Fan, heat sink and internal heat resolve every selection to its owning
        // body at add.
        let resolved = if matches!(
            kind,
            LoadTypes::FanAttributeLoadType
                | LoadTypes::HeatSinkLoadType
                | LoadTypes::ThermalInternalHeatLoadType
        ) {
            entities.iter().map(|e| EntityRef::body(e.body)).collect()
        } else {
            entities
        };
        let name = self.next_default_name(kind);
        self.items.push(Load::from_input(name, input, resolved));
        Ok(self.items.last().expect("just pushed"))
    }

    /// The document-only hydrostatic pressure load: entities can be replaced by
    /// other faces; an empty list and edges fail (§8.1). No factory exists for
    /// the kind (it is created when a document is read); `add` refuses the kind.
    pub fn add_hydrostatic_pressure(
        &mut self,
        entities: Vec<EntityRef>,
        pressure: f64,
        registry: &EntityRegistry,
    ) -> Result<&Load, SimError> {
        self.not_deleted()?;
        check_entities_for_kind(
            LoadTypes::HydrostaticPressureLoadType,
            &entities,
            self.model,
            registry,
        )?;
        if !pressure.is_finite() || pressure == 0.0 {
            return Err(bad_api(
                "the pressure must be finite and non-zero; the sign is unrestricted",
            ));
        }
        let name = self.next_default_name(LoadTypes::HydrostaticPressureLoadType);
        let mut load = Load::from_input(
            name,
            &LoadInput::new(LoadTypes::HydrostaticPressureLoadType, self.owner),
            entities,
        );
        load.value = pressure;
        self.items.push(load);
        Ok(self.items.last().expect("just pushed"))
    }
}

/// The bearing face rules of §8.1: targets must be cylindrical faces and several
/// faces must be coaxial (a non-coaxial pair fails).
fn check_bearing_faces(entities: &[EntityRef], registry: &EntityRegistry) -> Result<(), SimError> {
    let mut axes: Option<(Vector3, Vector3)> = None;
    for e in entities {
        let Some(axis) = registry.axis_of(e) else {
            return Err(bad_api("a bearing load requires cylindrical faces"));
        };
        match axes {
            None => axes = Some(axis),
            Some(first) => {
                if !axes_coaxial(first, axis) {
                    return Err(bad_api("the bearing faces are not coaxial"));
                }
            }
        }
    }
    Ok(())
}

/// The gravity / linear global direction-reference rule of §8.1: the direction
/// reference must be a face or an edge of this simulation model (a body or a
/// vertex fails); a circular edge fails for linear global loads, which accept a
/// linear edge, a planar face or a cylindrical face. (§8.3 also lists a vertex
/// for gravity; the §8.1 code-and-tests rule is the one implemented here.)
fn check_global_reference(
    r: &EntityRef,
    linear_global: bool,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    match r.kind {
        EntityKind::Edge => {
            if linear_global && registry.curve_of(r) != Some(crate::reference::EdgeCurve::Linear) {
                return Err(bad_api(
                    "a linear global load direction reference must be a linear edge",
                ));
            }
            Ok(())
        }
        EntityKind::Face => {
            if linear_global {
                match registry.surface_of(r) {
                    Some(crate::reference::FaceSurface::Planar)
                    | Some(crate::reference::FaceSurface::Cylindrical) => Ok(()),
                    _ => Err(bad_api(
                        "a linear global load direction reference must be a planar or cylindrical face",
                    )),
                }
            } else {
                Ok(())
            }
        }
        _ => Err(bad_api(
            "the direction reference must be a face or an edge of this simulation model",
        )),
    }
}

/// The angular global input rules of §8.1/§8.2: at least one of velocity and
/// acceleration and a given one non-zero; the mode known; the location reference
/// required and fitting the mode; the direction reference only in Normal mode
/// (then required, planar face or body with a planar face); the vector-definition
/// / mode relationship (Vector mode requires a `createByVector` definition,
/// Normal/Axis modes a `createByMagnitude` one — an embedded reference is not
/// supported, and an Angles definition is refused in every mode).
fn check_angular_input(
    input: &LoadInput,
    model: u32,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    if input.angular_velocity().is_none() && input.angular_acceleration().is_none() {
        return Err(bad_api(
            "at least one of angular velocity and angular acceleration is required",
        ));
    }
    if input
        .angular_velocity()
        .is_some_and(|v| !finite(v) || v.length() <= MODELING_TOLERANCE)
    {
        return Err(bad_api("the angular velocity must be finite and non-zero"));
    }
    if input
        .angular_acceleration()
        .is_some_and(|v| !finite(v) || v.length() <= MODELING_TOLERANCE)
    {
        return Err(bad_api(
            "the angular acceleration must be finite and non-zero",
        ));
    }
    let mode = input.direction_mode();
    if mode == AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode {
        return Err(bad_api("the direction mode is unknown"));
    }
    let location = input
        .location_reference()
        .ok_or_else(|| bad_api("the location reference is required in every mode"))?;
    check_location_reference(&location, mode, model, registry)?;
    if let Some(dir) = input.direction_reference() {
        if mode != AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode {
            return Err(bad_api(
                "the direction reference is only allowed in normal mode",
            ));
        }
        check_direction_reference(&dir, model, registry)?;
    } else if mode == AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode {
        return Err(bad_api("normal mode also needs a direction reference"));
    }
    if let Some(def) = input.vector_definition() {
        match (mode, def.kind()) {
            (
                AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                VectorDefinitionTypes::VectorVectorDefinitionType,
            ) => {}
            (
                AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode
                | AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                VectorDefinitionTypes::NormalVectorDefinitionType,
            ) => {}
            _ => {
                return Err(bad_api(
                    "vector mode requires a createByVector definition and normal or axis mode a createByMagnitude one without a reference",
                ));
            }
        }
    }
    Ok(())
}

impl Load {
    /// Builds a load from its input: every per-class property is copied and the
    /// default name is the one the collection handed out.
    fn from_input(name: String, input: &LoadInput, entities: Vec<EntityRef>) -> Self {
        Self {
            name,
            kind: input.kind(),
            entities,
            suppressed: false,
            visible: true,
            deleted: false,
            value: input.value(),
            definition: input.vector_definition().cloned(),
            remote_position: input.remote_position(),
            is_load_per_entity: false,
            acceleration: input.acceleration(),
            direction_mode: input.direction_mode(),
            angular_velocity: input.angular_velocity(),
            angular_acceleration: input.angular_acceleration(),
            axis_location: input.axis_location(),
            location_reference: input.location_reference(),
            direction_reference: input.direction_reference(),
            temperature: input.temperature(),
            convection_coefficient: input.convection_coefficient(),
            ambient_temperature: input.ambient_temperature(),
            emissivity: input.emissivity(),
            heat_power: input.heat_power(),
            is_per_unit_volume: input.is_per_unit_volume(),
            is_per_unit_area: input.is_per_unit_area(),
            is_simplify: input.is_simplify(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reference::{EntityKind, EntityRegistry};

    fn owner() -> OwnerId {
        OwnerId(7)
    }

    /// `createByMagnitude` maps to Normal with no reference and to Reference with
    /// one; the magnitude is kept verbatim, including negatives (U-20 a).
    #[test]
    fn magnitude_maps_to_normal_or_reference() {
        let d = VectorDefinition::create_by_magnitude(2.5, None).unwrap();
        assert_eq!(d.kind(), VectorDefinitionTypes::NormalVectorDefinitionType);
        assert_eq!(d.magnitude(), 2.5);
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r.add_entity(body, EntityKind::Face).unwrap();
        let d = VectorDefinition::create_by_magnitude(-3.0, Some(face)).unwrap();
        assert_eq!(
            d.kind(),
            VectorDefinitionTypes::ReferenceVectorDefinitionType
        );
        assert_eq!(
            d.magnitude(),
            -3.0,
            "a negative magnitude reverses the direction"
        );
        assert_eq!(d.reference(), Some(face));
    }

    /// `createByVector` gives the Vector type and keeps the components.
    #[test]
    fn vector_keeps_components() {
        let d = VectorDefinition::create_by_vector(Vector3::new(1.0, -2.0, 3.5)).unwrap();
        assert_eq!(d.kind(), VectorDefinitionTypes::VectorVectorDefinitionType);
        let v = d.vector().unwrap();
        assert_eq!((v.x, v.y, v.z), (1.0, -2.0, 3.5));
        assert_eq!(d.magnitude(), 0.0);
        assert_eq!(d.reference(), None);
    }

    /// `createByAngles` gives the Angles type with magnitude, rotations and
    /// reference.
    #[test]
    fn angles_keeps_rotations_and_reference() {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let edge = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let d = VectorDefinition::create_by_angles(1.0, Vector3::new(0.1, 0.2, 0.3), Some(edge))
            .unwrap();
        assert_eq!(d.kind(), VectorDefinitionTypes::AnglesVectorDefinitionType);
        assert_eq!(d.magnitude(), 1.0);
        let a = d.angles().unwrap();
        assert_eq!((a.x, a.y, a.z), (0.1, 0.2, 0.3));
        assert_eq!(d.reference(), Some(edge));
    }

    /// All three factories reject NaN and infinite inputs (test `VectorDefinition`).
    #[test]
    fn factories_reject_non_finite() {
        assert!(VectorDefinition::create_by_magnitude(f64::NAN, None).is_none());
        assert!(VectorDefinition::create_by_magnitude(f64::INFINITY, None).is_none());
        assert!(
            VectorDefinition::create_by_vector(Vector3::new(1.0, f64::NAN, 0.0)).is_none(),
            "a NaN component is refused"
        );
        assert!(
            VectorDefinition::create_by_angles(f64::INFINITY, Vector3::new(0.0, 0.0, 0.0), None)
                .is_none()
        );
        assert!(
            VectorDefinition::create_by_angles(1.0, Vector3::new(0.0, 0.0, 0.0), None).is_some(),
            "finite inputs are created even at zero magnitude; the load setters \
             reject the zero"
        );
    }

    /// The input setters store verbatim; only `remotePosition` runs a check:
    /// any kind other than force or moment fails with code 3, and null or
    /// non-finite positions fail with code 3 (U-19).
    #[test]
    fn input_setters_store_and_remote_position_is_kind_checked() {
        let mut input = LoadInput::new(LoadTypes::PressureLoadType, owner());
        input.set_entities(vec![EntityRef::body(3)]);
        assert_eq!(input.entities(), &[EntityRef::body(3)]);
        let err = input
            .set_remote_position(Some(Vector3::new(1.0, 0.0, 0.0)))
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(
            input.remote_position().is_none(),
            "the refused setter changed nothing"
        );

        let mut force = LoadInput::new(LoadTypes::ForceLoadType, owner());
        assert!(force.set_remote_position(None).is_err());
        assert!(
            force
                .set_remote_position(Some(Vector3::new(f64::NAN, 0.0, 0.0)))
                .is_err(),
            "a non-finite position is refused"
        );
        assert!(
            force
                .set_remote_position(Some(Vector3::new(4.0, 5.0, 6.0)))
                .is_ok()
        );
        assert_eq!(force.remote_position(), Some(Vector3::new(4.0, 5.0, 6.0)));

        let mut moment = LoadInput::new(LoadTypes::MomentLoadType, owner());
        assert!(
            moment
                .set_remote_position(Some(Vector3::new(0.0, 1.0, 0.0)))
                .is_ok()
        );

        // On the input, setting directionReference does not change directionMode.
        let mut angular = LoadInput::new(LoadTypes::AngularGlobalLoadType, owner());
        angular.set_direction_reference(Some(EntityRef::body(1)));
        assert_eq!(
            angular.direction_mode(),
            AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode
        );
    }

    /// The radiation factory always fails with code 5 and the fixed developer
    /// message (U-2).
    #[test]
    fn radiation_factory_always_fails_code_five() {
        let err = radiation_factory_error();
        assert_eq!(err.code(), ErrorCode::OperationFailed);
        assert_eq!(err.message(), NOT_IMPLEMENTED_MESSAGE);
    }

    // -- fixture helpers -----------------------------------------------------

    /// A registry with one body in model 0 and one planar face; returns the
    /// registry, the body id and the face.
    fn fixture() -> (EntityRegistry, u32, EntityRef) {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();
        (r, body, face)
    }

    fn lss_loads() -> Loads {
        Loads::new(owner(), 0, StudyTypes::LinearStaticStressStudyType)
    }

    // -- add: success paths and default names --------------------------------

    /// A pressure input added to an LSS collection creates a load with the
    /// port's default name (kind word + running per-kind number), the input's
    /// entities and value; a second pressure load gets the next number.
    #[test]
    fn pressure_round_trip_and_default_names() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        let input = loads
            .create_pressure_load_input(vec![face], 2.5)
            .expect("faces are accepted");
        let load = loads.add(Some(&input), &r).unwrap();
        assert_eq!(load.name(), "Pressure1");
        assert_eq!(load.kind(), LoadTypes::PressureLoadType);
        assert_eq!(load.pressure(), 2.5);
        assert_eq!(load.entities(), &[face]);

        let input2 = loads.create_pressure_load_input(vec![face], -1.0).unwrap();
        let load2 = loads.add(Some(&input2), &r).unwrap();
        assert_eq!(load2.name(), "Pressure2", "the running number is per kind");
        assert_eq!(load2.pressure(), -1.0);
        assert_eq!(loads.count(), 2);
    }

    /// A force load keeps its definition and entities; the factory rejects a
    /// body entity (the one-kind rule is an `add` rule).
    #[test]
    fn force_keeps_definition_and_entities() {
        let (mut r, body, face) = fixture();
        let edge = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let edge2 = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let loads = lss_loads();
        let def = VectorDefinition::create_by_magnitude(10.0, None).unwrap();
        let input = loads
            .create_force_load_input(vec![edge, edge2], def.clone())
            .unwrap();
        let mut loads = loads;
        let load = loads.add(Some(&input), &r).unwrap();
        assert_eq!(load.name(), "Force1");
        let d = load.definition().unwrap();
        assert_eq!(d.kind(), VectorDefinitionTypes::NormalVectorDefinitionType);
        assert_eq!(d.magnitude(), 10.0);
        assert_eq!(load.entities(), &[edge, edge2]);

        assert!(
            loads
                .create_force_load_input(vec![EntityRef::body(body)], def.clone())
                .is_none(),
            "a body is not an accepted force entity"
        );
        let vertex = r.add_entity(body, EntityKind::Vertex).unwrap();
        assert!(
            loads
                .create_force_load_input(vec![face, vertex], def)
                .is_some(),
            "the factory checks each entity's kind, the one-kind rule is an add rule"
        );
    }

    // -- add: rejection paths (all code 3) ------------------------------------

    /// `add(null)` fails and an input stamped for another study fails.
    #[test]
    fn add_rejects_null_and_foreign_input() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        assert_eq!(
            loads.add(None, &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let foreign = Loads::new(OwnerId(99), 0, StudyTypes::LinearStaticStressStudyType);
        let input = foreign.create_pressure_load_input(vec![face], 1.0).unwrap();
        assert_eq!(
            loads.add(Some(&input), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "an input created for another study fails"
        );
    }

    /// Mixed entity kinds and unsupported entity kinds for the load kind fail.
    #[test]
    fn add_rejects_mixed_and_unsupported_kinds() {
        let (mut r, body, face) = fixture();
        let vertex = r.add_entity(body, EntityKind::Vertex).unwrap();
        let mut loads = lss_loads();

        let def = VectorDefinition::create_by_magnitude(1.0, None).unwrap();
        let mixed = loads
            .create_force_load_input(vec![face, vertex], def.clone())
            .unwrap();
        assert_eq!(
            loads.add(Some(&mixed), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "a face and a vertex are mixed kinds"
        );

        // The factory checks each entity's kind, so a vertex never reaches a
        // pressure input through it; build the bad input directly (§8.2: the
        // input setter runs no checks).
        let mut pressure_on_vertex = LoadInput::new(LoadTypes::PressureLoadType, owner());
        pressure_on_vertex.set_entities(vec![vertex]);
        assert_eq!(
            loads.add(Some(&pressure_on_vertex), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "pressure takes faces only"
        );

        let empty = loads.create_pressure_load_input(vec![], 1.0).unwrap();
        assert_eq!(
            loads.add(Some(&empty), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "an empty entity list fails"
        );
    }

    /// The value rules at add: pressure 0.0 and NaN fail, a zero force fails, a
    /// sub-tolerance acceleration fails and a zero gravity acceleration fails.
    #[test]
    fn add_enforces_value_rules() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();

        let zero_p = loads.create_pressure_load_input(vec![face], 0.0).unwrap();
        assert_eq!(
            loads.add(Some(&zero_p), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let nan_p = loads
            .create_pressure_load_input(vec![face], f64::NAN)
            .unwrap();
        assert!(loads.add(Some(&nan_p), &r).is_err());

        let zero_force = VectorDefinition::create_by_magnitude(0.0, None);
        assert!(
            zero_force.is_some(),
            "the factory creates it; add rejects the zero"
        );
        let fi = loads
            .create_force_load_input(vec![face], zero_force.unwrap())
            .unwrap();
        assert_eq!(
            loads.add(Some(&fi), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        let tol = VectorDefinition::create_by_magnitude(MODELING_TOLERANCE, None).unwrap();
        let ti = loads.create_force_load_input(vec![face], tol).unwrap();
        assert!(
            loads.add(Some(&ti), &r).is_err(),
            "a magnitude at the modeling tolerance is rejected"
        );

        let zero_g = loads.create_gravity_load_input(Vector3::ZERO);
        assert!(zero_g.is_some());
        assert!(
            loads.add(Some(&zero_g.unwrap()), &r).is_err(),
            "a zero gravity acceleration fails"
        );
        assert!(
            loads
                .create_gravity_load_input(Vector3::new(f64::NAN, 0.0, 0.0))
                .is_none(),
            "the gravity factory refuses non-finite acceleration"
        );
    }

    /// A structural load input fails on a thermal study; the thermal loads
    /// themselves are accepted.
    #[test]
    fn thermal_study_rejects_structural_inputs() {
        let (r, _body, face) = fixture();
        let mut thermal = Loads::new(owner(), 0, StudyTypes::ThermalStudyType);
        let pressure = thermal.create_pressure_load_input(vec![face], 1.0).unwrap();
        assert_eq!(
            thermal.add(Some(&pressure), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        let temp = thermal
            .create_applied_temperature_load_input(vec![face], 300.0)
            .unwrap();
        assert!(thermal.add(Some(&temp), &r).is_ok());

        // A thermal-stress study accepts structural loads.
        let mut stress = Loads::new(owner(), 0, StudyTypes::ThermalStressStudyType);
        let p2 = stress.create_pressure_load_input(vec![face], 1.0).unwrap();
        assert!(stress.add(Some(&p2), &r).is_ok());
    }

    /// Only one linear global load per load case; another load case may hold its
    /// own (`SimBodyLoadAlreadyExists`).
    #[test]
    fn second_linear_global_in_same_case_fails() {
        let r = EntityRegistry::new();
        let mut loads = lss_loads();
        let a = loads
            .create_linear_global_load_input(Vector3::new(0.0, -981.0, 0.0))
            .unwrap();
        assert!(loads.add(Some(&a), &r).is_ok());
        let b = loads
            .create_linear_global_load_input(Vector3::new(981.0, 0.0, 0.0))
            .unwrap();
        assert_eq!(
            loads.add(Some(&b), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        let other = Loads::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        let c = other
            .create_linear_global_load_input(Vector3::new(1.0, 0.0, 0.0))
            .unwrap();
        let mut other = other;
        assert!(
            other.add(Some(&c), &r).is_ok(),
            "another load case may hold its own"
        );
    }

    // -- deleteMe -------------------------------------------------------------

    /// Gravity refuses deletion (false); the other created loads are deleted,
    /// `itemByName` no longer finds them, a second call raises code 4 and every
    /// setter on the deleted load fails code 4 (test `LoadsDelete`, U-21).
    #[test]
    fn delete_semantics() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        let g = loads
            .create_gravity_load_input(Vector3::new(0.0, -981.0, 0.0))
            .unwrap();
        loads.add(Some(&g), &r).unwrap();
        let p = loads.create_pressure_load_input(vec![face], 1.0).unwrap();
        loads.add(Some(&p), &r).unwrap();

        let g_idx = loads
            .items()
            .iter()
            .position(|l| l.kind() == LoadTypes::GravityLoadType)
            .unwrap();
        let p_idx = loads
            .items()
            .iter()
            .position(|l| l.kind() == LoadTypes::PressureLoadType)
            .unwrap();

        assert!(
            !loads.items_mut()[g_idx].delete_me().unwrap(),
            "gravity refuses deletion"
        );
        assert!(loads.items_mut()[p_idx].delete_me().unwrap());
        assert!(
            loads.item_by_name("Pressure1").unwrap().is_none(),
            "a deleted load is no longer found"
        );
        assert_eq!(loads.count(), 1, "only the gravity load is live");

        assert_eq!(
            loads.items_mut()[p_idx].delete_me().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted,
            "calling deleteMe again on a deleted load raises"
        );
        assert_eq!(
            loads.items_mut()[p_idx].set_name("X").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted,
            "every setter on a deleted load fails code 4"
        );
    }

    // -- kind-specific setters --------------------------------------------------

    /// The pressure setter: 0.0 and NaN fail, the sign is otherwise unrestricted
    /// (U-18 for solid bodies); the setter is refused on other kinds.
    #[test]
    fn pressure_setter_rules() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        let input = loads.create_pressure_load_input(vec![face], 1.0).unwrap();
        let mut load = loads.add(Some(&input), &r).unwrap().clone();

        assert!(load.set_pressure(0.0).is_err());
        assert!(load.set_pressure(f64::NAN).is_err());
        assert!(load.set_pressure(f64::INFINITY).is_err());
        assert!(load.set_pressure(-2.0).is_ok(), "the sign is unrestricted");
        assert_eq!(load.pressure(), -2.0);

        let g = loads
            .create_gravity_load_input(Vector3::new(0.0, -981.0, 0.0))
            .unwrap();
        let mut gravity = loads.add(Some(&g), &r).unwrap().clone();
        assert_eq!(
            gravity.set_pressure(1.0).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "pressure is refused on a gravity load"
        );
    }

    /// The thermal ranges: applied temperature finite and >= 0 K (0 accepted),
    /// convection coefficient finite and > 0, ambient temperature finite and
    /// >= 0 K.
    #[test]
    fn thermal_setter_rules() {
        let (r, _body, face) = fixture();
        let mut loads = Loads::new(owner(), 0, StudyTypes::ThermalStudyType);
        let t = loads
            .create_applied_temperature_load_input(vec![face], 300.0)
            .unwrap();
        let mut temp = loads.add(Some(&t), &r).unwrap().clone();
        assert!(temp.set_temperature(-1.0).is_err());
        assert!(temp.set_temperature(-1000.0).is_err());
        assert!(temp.set_temperature(f64::NAN).is_err());
        assert!(temp.set_temperature(0.0).is_ok(), "0 K is accepted");
        assert_eq!(temp.temperature(), Some(0.0));

        let c = loads
            .create_thermal_convection_load_input(vec![face], 50.0, 300.0)
            .unwrap();
        let mut conv = loads.add(Some(&c), &r).unwrap().clone();
        assert!(conv.set_convection_coefficient(0.0).is_err());
        assert!(conv.set_convection_coefficient(-1.0).is_err());
        assert!(conv.set_convection_coefficient(f64::INFINITY).is_err());
        assert!(conv.set_convection_coefficient(0.5).is_ok());
        assert_eq!(conv.convection_coefficient(), Some(0.5));
        assert!(conv.set_ambient_temperature(-1.0).is_err());
        assert!(conv.set_ambient_temperature(273.15).is_ok());
    }

    /// A remote force: the input's `remotePosition` is what makes it remote
    /// (U-19); an existing remote load's position can be changed; `true` on
    /// `isLoadPerEntity` fails on a remote load; converting a non-remote force
    /// or moment to remote fails code 3.
    #[test]
    fn remote_force_lifecycle() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        let def = VectorDefinition::create_by_magnitude(100.0, None).unwrap();
        let mut input = loads.create_force_load_input(vec![face], def).unwrap();
        input
            .set_remote_position(Some(Vector3::new(1.0, 2.0, 3.0)))
            .unwrap();
        let mut remote = loads.add(Some(&input), &r).unwrap().clone();
        assert!(remote.is_remote());
        assert_eq!(remote.remote_position(), Some(Vector3::new(1.0, 2.0, 3.0)));

        assert!(
            remote
                .set_remote_position(Vector3::new(4.0, 5.0, 6.0))
                .is_ok(),
            "a remote load's position can be changed"
        );
        assert_eq!(remote.remote_position(), Some(Vector3::new(4.0, 5.0, 6.0)));
        assert!(
            remote.set_is_load_per_entity(true).is_err(),
            "isLoadPerEntity(true) fails on a remote force"
        );

        // A non-remote force cannot be converted to remote.
        let plain = loads
            .create_force_load_input(
                vec![face],
                VectorDefinition::create_by_magnitude(1.0, None).unwrap(),
            )
            .unwrap();
        let mut plain = loads.add(Some(&plain), &r).unwrap().clone();
        assert!(!plain.is_remote());
        assert_eq!(
            plain
                .set_remote_position(Vector3::new(0.0, 0.0, 1.0))
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );

        // A non-remote moment cannot be converted to remote either.
        let m = loads
            .create_moment_load_input(
                vec![face],
                VectorDefinition::create_by_magnitude(1.0, None).unwrap(),
            )
            .unwrap();
        let mut moment = loads.add(Some(&m), &r).unwrap().clone();
        assert!(
            moment
                .set_remote_position(Vector3::new(1.0, 0.0, 0.0))
                .is_err()
        );
    }

    // -- entities setter --------------------------------------------------------

    /// `entities` replaces the targets and keeps the other properties; mixed
    /// kinds and unsupported kinds are rejected; the hydrostatic pressure load
    /// accepts other faces and refuses an empty list and edges.
    #[test]
    fn entities_setter_rules() {
        let (mut r, body, face) = fixture();
        let face2 = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();
        let edge = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let vertex = r.add_entity(body, EntityKind::Vertex).unwrap();

        let mut loads = lss_loads();
        let input = loads.create_pressure_load_input(vec![face], 2.0).unwrap();
        let mut load = loads.add(Some(&input), &r).unwrap().clone();
        assert!(
            load.set_entities(vec![face2], 0, &r).is_ok(),
            "the targets are replaced"
        );
        assert_eq!(load.entities(), &[face2]);
        assert_eq!(load.pressure(), 2.0, "the other properties are kept");
        assert!(load.set_entities(vec![face, vertex], 0, &r).is_err());
        assert!(
            load.set_entities(vec![edge], 0, &r).is_err(),
            "edges are not faces"
        );

        let mut hydro = Loads::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        let mut h = hydro
            .add_hydrostatic_pressure(vec![face], 3.0, &r)
            .unwrap()
            .clone();
        assert_eq!(h.kind(), LoadTypes::HydrostaticPressureLoadType);
        assert!(
            h.set_entities(vec![face2], 0, &r).is_ok(),
            "other faces replace it"
        );
        assert!(
            hydro.add_hydrostatic_pressure(vec![], 3.0, &r).is_err(),
            "an empty list fails"
        );
        assert!(
            hydro.add_hydrostatic_pressure(vec![edge], 3.0, &r).is_err(),
            "edges fail"
        );
    }

    // -- bearing coaxiality ------------------------------------------------------

    /// Bearing targets must be cylindrical faces and several faces must be
    /// coaxial; a non-coaxial pair and a non-cylindrical face fail.
    #[test]
    fn bearing_coaxiality() {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let coax1 = r
            .add_cylindrical_face_with_axis(body, Vector3::ZERO, Vector3::new(0.0, 0.0, 1.0))
            .unwrap();
        let coax2 = r
            .add_cylindrical_face_with_axis(
                body,
                Vector3::new(0.0, 0.0, 5.0),
                Vector3::new(0.0, 0.0, -1.0),
            )
            .unwrap();
        let offset = r
            .add_cylindrical_face_with_axis(
                body,
                Vector3::new(10.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap();
        let planar = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();

        let mut loads = lss_loads();
        let def = VectorDefinition::create_by_magnitude(50.0, None).unwrap();
        let ok = loads
            .create_bearing_load_input(vec![coax1, coax2], def.clone())
            .unwrap();
        assert!(
            loads.add(Some(&ok), &r).is_ok(),
            "coaxial faces (opposite directions, offset point on the axis) are accepted"
        );

        let bad = loads
            .create_bearing_load_input(vec![coax1, offset], def.clone())
            .unwrap();
        assert_eq!(
            loads.add(Some(&bad), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "a non-coaxial pair fails"
        );

        let flat = loads.create_bearing_load_input(vec![planar], def).unwrap();
        assert!(
            loads.add(Some(&flat), &r).is_err(),
            "a planar face is not cylindrical"
        );
    }

    // -- definition reference rules (§8.3) ---------------------------------------

    /// A force direction reference must be a linear edge or a face: a vertex
    /// fails, a circular edge fails, an Angles reference that is a vertex fails.
    #[test]
    fn definition_reference_rules() {
        let (mut r, body, face) = fixture();
        let vertex = r.add_entity(body, EntityKind::Vertex).unwrap();
        let linear = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let circular = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Circular)
            .unwrap();

        let mut loads = lss_loads();
        let on_vertex = VectorDefinition::create_by_magnitude(1.0, Some(vertex)).unwrap();
        let i = loads
            .create_force_load_input(vec![face], on_vertex)
            .unwrap();
        assert_eq!(
            loads.add(Some(&i), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "a vertex reference fails"
        );

        let on_circular = VectorDefinition::create_by_magnitude(1.0, Some(circular)).unwrap();
        let i2 = loads
            .create_force_load_input(vec![face], on_circular)
            .unwrap();
        assert!(
            loads.add(Some(&i2), &r).is_err(),
            "a circular edge reference fails"
        );

        let angles_vertex =
            VectorDefinition::create_by_angles(1.0, Vector3::new(0.1, 0.0, 0.0), Some(vertex))
                .unwrap();
        let i3 = loads
            .create_force_load_input(vec![face], angles_vertex)
            .unwrap();
        assert!(
            loads.add(Some(&i3), &r).is_err(),
            "an Angles definition whose reference is a vertex fails"
        );

        let on_linear = VectorDefinition::create_by_magnitude(1.0, Some(linear)).unwrap();
        let i4 = loads
            .create_force_load_input(vec![face], on_linear)
            .unwrap();
        assert!(
            loads.add(Some(&i4), &r).is_ok(),
            "a linear edge is accepted"
        );

        let on_face = VectorDefinition::create_by_magnitude(1.0, Some(face)).unwrap();
        let i5 = loads.create_force_load_input(vec![face], on_face).unwrap();
        assert!(loads.add(Some(&i5), &r).is_ok(), "a face is accepted");
    }

    // -- angular global ------------------------------------------------------------

    /// The angular factory: both vectors null means the input is not created;
    /// the target entities must be faces or bodies.
    #[test]
    fn angular_factory_rules() {
        let (_r, body, face) = fixture();
        let loads = lss_loads();
        assert!(
            loads
                .create_angular_global_load_input(
                    vec![face],
                    AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    None,
                    None,
                    None,
                )
                .is_none(),
            "both vectors null: the input is not created"
        );
        let edge = EntityRef::entity(body, 99, EntityKind::Edge);
        assert!(
            loads
                .create_angular_global_load_input(
                    vec![edge],
                    AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    None,
                    Some(Vector3::new(0.0, 0.0, 1.0)),
                    None,
                )
                .is_none(),
            "an edge is not a target face or body"
        );
    }

    /// The angular add rules: Unknown mode fails, the location reference is
    /// required, normal mode also needs a direction reference, the direction
    /// reference is only allowed in normal mode, Vector mode requires a
    /// `createByVector` definition.
    #[test]
    fn angular_add_rules() {
        let (mut r, body, face) = fixture();
        let planar = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();
        let linear = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let cyl = r
            .add_cylindrical_face_with_axis(body, Vector3::ZERO, Vector3::new(0.0, 0.0, 1.0))
            .unwrap();
        let mut loads = lss_loads();
        let vel = Some(Vector3::new(0.0, 0.0, 10.0));

        let unknown = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::UnknownAngularGlobalDirectionMode,
                Vector3::ZERO,
                Some(linear),
                vel,
                None,
            )
            .unwrap();
        assert_eq!(
            loads.add(Some(&unknown), &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "UnknownAngularGlobalDirectionMode fails"
        );

        let no_location = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                Vector3::ZERO,
                None,
                vel,
                None,
            )
            .unwrap();
        assert!(
            loads.add(Some(&no_location), &r).is_err(),
            "the location reference is required in every mode"
        );

        let axis_ok = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                Vector3::ZERO,
                Some(cyl),
                vel,
                None,
            )
            .unwrap();
        assert!(
            loads.add(Some(&axis_ok), &r).is_ok(),
            "a cylindrical-face location in axis mode"
        );

        let axis_bad_location = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                Vector3::ZERO,
                Some(planar),
                vel,
                None,
            )
            .unwrap();
        assert!(
            loads.add(Some(&axis_bad_location), &r).is_err(),
            "a planar-face location does not fit axis mode"
        );

        let normal_missing_dir = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode,
                Vector3::ZERO,
                Some(planar),
                vel,
                None,
            )
            .unwrap();
        assert!(
            loads.add(Some(&normal_missing_dir), &r).is_err(),
            "normal mode also needs a direction reference"
        );

        let normal_ok = {
            let mut i = loads
                .create_angular_global_load_input(
                    vec![face],
                    AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    Some(planar),
                    vel,
                    None,
                )
                .unwrap();
            i.set_direction_reference(Some(face));
            i
        };
        assert!(loads.add(Some(&normal_ok), &r).is_ok());

        let dir_in_axis = {
            let mut i = loads
                .create_angular_global_load_input(
                    vec![face],
                    AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    Some(cyl),
                    vel,
                    None,
                )
                .unwrap();
            i.set_direction_reference(Some(face));
            i
        };
        assert!(
            loads.add(Some(&dir_in_axis), &r).is_err(),
            "the direction reference is only allowed in normal mode"
        );

        let vector_mode = {
            let mut i = loads
                .create_angular_global_load_input(
                    vec![face],
                    AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    Some(planar),
                    vel,
                    None,
                )
                .unwrap();
            i.set_vector_definition(Some(
                VectorDefinition::create_by_magnitude(1.0, None).unwrap(),
            ));
            i
        };
        assert!(
            loads.add(Some(&vector_mode), &r).is_err(),
            "Vector mode requires a createByVector definition"
        );

        let vector_ok = {
            let mut i = loads
                .create_angular_global_load_input(
                    vec![face],
                    AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                    Vector3::ZERO,
                    Some(planar),
                    vel,
                    None,
                )
                .unwrap();
            i.set_vector_definition(Some(
                VectorDefinition::create_by_vector(Vector3::new(0.0, 0.0, 1.0)).unwrap(),
            ));
            i
        };
        assert!(loads.add(Some(&vector_ok), &r).is_ok());
    }

    /// Mode switching on an existing angular load: axis <-> vector and normal ->
    /// axis/vector check the references; switching to normal by setting
    /// `directionMode` returns false; setting `directionReference` stores the
    /// reference and enters normal mode; clearing it is allowed only outside
    /// normal mode.
    #[test]
    fn angular_mode_switching() {
        let (mut r, body, face) = fixture();
        let planar = r
            .add_face_with_surface(body, crate::reference::FaceSurface::Planar)
            .unwrap();
        let cyl = r
            .add_cylindrical_face_with_axis(body, Vector3::ZERO, Vector3::new(0.0, 0.0, 1.0))
            .unwrap();
        let vertex = r.add_entity(body, EntityKind::Vertex).unwrap();
        let mut loads = lss_loads();
        let mut input = loads
            .create_angular_global_load_input(
                vec![face],
                AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                Vector3::ZERO,
                Some(cyl),
                Some(Vector3::new(0.0, 0.0, 1.0)),
                None,
            )
            .unwrap();
        input.set_vector_definition(Some(
            VectorDefinition::create_by_magnitude(1.0, None).unwrap(),
        ));
        let mut load = loads.add(Some(&input), &r).unwrap().clone();
        assert_eq!(
            load.direction_mode(),
            AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode
        );

        assert!(
            !load
                .set_direction_mode(
                    AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode,
                    0,
                    &r
                )
                .unwrap(),
            "switching to normal by setting directionMode returns false"
        );
        assert_eq!(
            load.direction_mode(),
            AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
            "the refused switch changed nothing"
        );

        assert!(
            load.set_direction_mode(
                AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                0,
                &r
            )
            .is_err(),
            "axis to vector: the cylindrical-face location does not fit vector mode"
        );
        assert!(
            load.set_location_reference(vertex, 0, &r).is_ok(),
            "a vertex fits vector mode"
        );
        assert!(
            load.set_direction_mode(
                AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode,
                0,
                &r
            )
            .is_ok()
        );
        assert_eq!(
            load.direction_mode(),
            AngularGlobalDirectionModes::VectorAngularGlobalDirectionMode
        );

        // Setting directionReference enters normal mode in one edit.
        assert!(load.set_direction_reference(Some(planar), 0, &r).is_ok());
        assert_eq!(
            load.direction_mode(),
            AngularGlobalDirectionModes::NormalAngularGlobalDirectionMode
        );
        assert_eq!(load.direction_reference(), Some(planar));

        // In normal mode, setting directionReference only updates the reference.
        assert!(load.set_direction_reference(Some(face), 0, &r).is_ok());
        assert_eq!(load.direction_reference(), Some(face));

        // Clearing is allowed only when the mode is not normal.
        assert!(load.set_direction_reference(None, 0, &r).is_err());
        assert!(
            load.set_direction_mode(
                AngularGlobalDirectionModes::AxisAngularGlobalDirectionMode,
                0,
                &r
            )
            .is_err(),
            "the vertex location does not fit axis mode"
        );
    }

    // -- collection queries --------------------------------------------------------

    /// `item` out of range fails code 3; `itemByName` with an empty name fails
    /// code 3 and an unknown name returns null without an error; the collection
    /// visibility hides every load.
    #[test]
    fn collection_queries_and_visibility() {
        let (r, _body, face) = fixture();
        let mut loads = lss_loads();
        let input = loads.create_pressure_load_input(vec![face], 1.0).unwrap();
        loads.add(Some(&input), &r).unwrap();

        assert!(loads.item(0).is_ok());
        assert_eq!(
            loads.item(1).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "index 1 is out of the range 0..1"
        );
        assert_eq!(
            loads.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(
            loads.item_by_name("Nope").unwrap().is_none(),
            "an unknown name returns null without an error"
        );

        assert!(loads.is_visible());
        let load = loads.item(0).unwrap();
        assert!(load.is_visible_in(loads.is_visible()));
        loads.set_visible(false).unwrap();
        assert!(!loads.is_visible());
        assert!(
            !loads.item(0).unwrap().is_visible_in(loads.is_visible()),
            "a hidden collection hides every load"
        );
    }

    // -- health ----------------------------------------------------------------------

    /// The health re-resolution: suppressed -> Excluded; a lost body -> Invalid;
    /// a lost face with a live body -> LostReference (via `object_health`).
    #[test]
    fn health_status_rules() {
        let (mut r, body, face) = fixture();
        let mut loads = lss_loads();
        let input = loads.create_pressure_load_input(vec![face], 1.0).unwrap();
        let mut load = loads.add(Some(&input), &r).unwrap().clone();
        assert_eq!(
            load.health_status(&r),
            crate::enums::HealthStatuses::UpToDateHealthStatus
        );

        load.set_suppressed(true).unwrap();
        assert_eq!(
            load.health_status(&r),
            crate::enums::HealthStatuses::ExcludedHealthStatus,
            "a suppressed load reports Excluded"
        );
        load.set_suppressed(false).unwrap();

        r.remove_body(body);
        assert_eq!(
            load.health_status(&r),
            crate::enums::HealthStatuses::InvalidHealthStatus,
            "deleting the only body loses every reference"
        );
    }
}
