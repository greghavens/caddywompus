//! Connectors (§10): the per-study [`Connectors`] collection of rigid-body and
//! bolt connectors, their input factories, and the bolt geometry vocabulary
//! ([`BoltConnectorDefinition`], [`PreloadDefinition`]).
//!
//! The study owns the collection (it is null on study types that do not support
//! connectors, §5.1 — the study module enforces that). Like the other setup
//! inputs, every connector input carries an [`OwnerId`](crate::constraints::OwnerId)
//! identity stamp, so an input created for a different study fails at `add`
//! with code 3 (§10.1).
//!
//! # Port fixtures (the spec does not settle these; they are reported with the
//! build, not kept in the crate)
//!
//! * Default connector names are the kind word plus the collection's running
//!   number for that kind (`RigidBodyConnector1`, `BoltConnector2`, ...), the
//!   same convention as the load names of §8.
//! * The geometry registry records no dimensions: the bolt-head diameter
//!   inference is not resolvable, so a `diameter` of 0 stays "infer" and is not
//!   re-checked at assignment. The length / usable-thread-length inference of
//!   U-13 b runs against the thread face's recorded engagement range: a face
//!   without one cannot be inferred from, and both inferred dimensions equal
//!   the far end of the range (a fully threaded bolt spanning the head plane
//!   to the far end of the threaded region).
//! * "Closed" is not tracked on circular edges; every circular edge counts as
//!   a closed one. Concavity is not tracked on cylindrical faces; every
//!   cylindrical face counts as a concave thread location.
//! * Materials are name strings (no material library exists in the port): a
//!   named material resolves to itself, so `material` never raises, and the
//!   non-overridden elastic-property getters report `None` (no design-body
//!   material is modeled to resolve from).

use std::collections::BTreeMap;

use crate::constraints::OwnerId;
use crate::enums::{
    BoltConnectorSubTypes, BoltPreloadTypes, ConnectorTypes, HealthStatuses, RigidConnectorTypes,
};
use crate::error::{ErrorCode, SimError};
use crate::reference::{
    EdgeCurve, EntityKind, EntityRef, EntityRegistry, FaceSurface, object_health,
};
use crate::values::{AxisMaskDefinition, OptionalDouble};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// The spec's positivity rule for the f64 arguments: NaN fails (comparisons
/// are false), infinity passes, exactly as the reference behaves.
fn is_positive(value: f64) -> bool {
    value > 0.0
}

/// The four custom-material values of `assignCustomMaterial`, in the order
/// (elastic modulus, Poisson's ratio, thermal expansion coefficient, density).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct CustomMaterial(
    pub(crate) f64,
    pub(crate) f64,
    pub(crate) f64,
    pub(crate) f64,
);

// -- BoltConnectorDefinition (§10.4) -----------------------------------------

/// An immutable bolt-connector definition snapshot; all lengths are in cm.
///
/// `subType` is fixed by the factory that built the definition. `diameter` 0
/// means "infer from the bolt-head geometry" (the port cannot resolve it; see
/// the module notes). `length` and `usableThreadLength` are empty for the
/// BoltWithNut subtype; 0 means "infer" for the ThreadedHole subtype.
#[derive(Debug, Clone, PartialEq)]
pub struct BoltConnectorDefinition {
    pub(crate) sub_type: BoltConnectorSubTypes,
    pub(crate) diameter: f64,
    pub(crate) head_washer_height: OptionalDouble,
    pub(crate) length: OptionalDouble,
    pub(crate) usable_thread_length: OptionalDouble,
    pub(crate) nut_washer_height: OptionalDouble,
}

impl BoltConnectorDefinition {
    /// `createBoltWithNutSubtype(diameter = 0, headWasherHeight = null,
    /// nutWasherHeight = null)`: `diameter` must be > 0, or 0 to infer it;
    /// each washer height, if set, must be > 0. Returns null if any argument
    /// is invalid.
    #[must_use]
    pub fn create_bolt_with_nut_subtype(
        diameter: f64,
        head_washer_height: Option<f64>,
        nut_washer_height: Option<f64>,
    ) -> Option<Self> {
        // Invalid when negative or NaN (0 is the infer value).
        if diameter < 0.0 || diameter.is_nan() {
            return None;
        }
        if let Some(h) = head_washer_height
            && !is_positive(h)
        {
            return None;
        }
        if let Some(h) = nut_washer_height
            && !is_positive(h)
        {
            return None;
        }
        Some(Self {
            sub_type: BoltConnectorSubTypes::BoltWithNutSubType,
            diameter,
            head_washer_height: optional_of(head_washer_height),
            // Only the ThreadedHole subtype carries length / usable thread.
            length: OptionalDouble::create(),
            usable_thread_length: OptionalDouble::create(),
            nut_washer_height: optional_of(nut_washer_height),
        })
    }

    /// `createThreadedHoleSubtype(diameter = 0, length = 0, usableThreadLength
    /// = 0, headWasherHeight = null)`: `length` must be greater than 0 and >=
    /// `usableThreadLength` when both are given; `usableThreadLength` must be
    /// greater than 0 and <= `length`; 0 means infer for each of them, and the
    /// factory's order check applies only when both are non-zero. Returns null
    /// if any argument is invalid.
    #[must_use]
    pub fn create_threaded_hole_subtype(
        diameter: f64,
        length: f64,
        usable_thread_length: f64,
        head_washer_height: Option<f64>,
    ) -> Option<Self> {
        // Invalid when negative or NaN (0 is the infer value).
        if diameter < 0.0 || diameter.is_nan() {
            return None;
        }
        if let Some(h) = head_washer_height
            && !is_positive(h)
        {
            return None;
        }
        // 0 means infer; any other value must be positive.
        if length != 0.0 && !is_positive(length) {
            return None;
        }
        if usable_thread_length != 0.0 && !is_positive(usable_thread_length) {
            return None;
        }
        // The order check applies only when both are non-zero (and both are
        // then known positive, so NaN cannot reach it).
        if length != 0.0 && usable_thread_length != 0.0 && length < usable_thread_length {
            return None;
        }
        Some(Self {
            sub_type: BoltConnectorSubTypes::ThreadedHoleSubType,
            diameter,
            head_washer_height: optional_of(head_washer_height),
            // 0 means "infer": an empty OptionalDouble carries the inference.
            length: optional_or_infer(length),
            usable_thread_length: optional_or_infer(usable_thread_length),
            nut_washer_height: OptionalDouble::create(),
        })
    }

    /// `subType`: fixed by the factory that built the definition.
    #[must_use]
    pub const fn sub_type(&self) -> BoltConnectorSubTypes {
        self.sub_type
    }

    /// `diameter`: 0 means "infer from the bolt-head geometry".
    #[must_use]
    pub const fn diameter(&self) -> f64 {
        self.diameter
    }

    /// `headWasherHeight`: empty means no head washer; allowed for both
    /// subtypes.
    #[must_use]
    pub fn head_washer_height(&self) -> &OptionalDouble {
        &self.head_washer_height
    }

    /// `length`: only has a value for the ThreadedHole subtype; empty (0 =
    /// infer) means infer.
    #[must_use]
    pub fn length(&self) -> &OptionalDouble {
        &self.length
    }

    /// `usableThreadLength`: only has a value for the ThreadedHole subtype;
    /// empty (0 = infer) means infer.
    #[must_use]
    pub fn usable_thread_length(&self) -> &OptionalDouble {
        &self.usable_thread_length
    }

    /// `nutWasherHeight`: only has a value for the BoltWithNut subtype when a
    /// nut washer is present.
    #[must_use]
    pub fn nut_washer_height(&self) -> &OptionalDouble {
        &self.nut_washer_height
    }
}

/// The `OptionalDouble` of an optional factory argument: set values become a
/// held value, `None` stays empty.
fn optional_of(value: Option<f64>) -> OptionalDouble {
    match value {
        Some(v) => OptionalDouble::create_by_real(v),
        None => OptionalDouble::create(),
    }
}

/// The ThreadedHole length members: 0 means "infer", so it stays empty; any
/// other (validated positive) value is held.
fn optional_or_infer(value: f64) -> OptionalDouble {
    if value == 0.0 {
        OptionalDouble::create()
    } else {
        OptionalDouble::create_by_real(value)
    }
}

// -- PreloadDefinition (§10.4) -------------------------------------------------

/// An immutable bolt-preload snapshot. `preloadValue` is a force
/// (kg*cm/s^2) for axial and a moment (kg*cm^2/s^2) for torque, returned
/// exactly as passed. `torqueCoefficient` is only meaningful for torque and is
/// always 0 for axial.
#[derive(Debug, Clone, PartialEq)]
pub struct PreloadDefinition {
    pub(crate) preload_type: BoltPreloadTypes,
    pub(crate) preload_value: f64,
    pub(crate) torque_coefficient: f64,
}

impl PreloadDefinition {
    /// `createAxialPreload(preloadValue)`: the value must be finite (NaN and
    /// Inf give null); negative and zero are allowed.
    #[must_use]
    pub fn create_axial_preload(preload_value: f64) -> Option<Self> {
        if !preload_value.is_finite() {
            return None;
        }
        Some(Self {
            preload_type: BoltPreloadTypes::AxialBoltPreloadType,
            preload_value,
            // Always 0 for axial.
            torque_coefficient: 0.0,
        })
    }

    /// `createTorquePreload(preloadValue, torqueCoefficient)`: the value must
    /// be finite and the coefficient > 0.
    #[must_use]
    pub fn create_torque_preload(preload_value: f64, torque_coefficient: f64) -> Option<Self> {
        if !preload_value.is_finite() || !is_positive(torque_coefficient) {
            return None;
        }
        Some(Self {
            preload_type: BoltPreloadTypes::TorqueBoltPreloadType,
            preload_value,
            torque_coefficient,
        })
    }

    /// `preloadType`: `AxialBoltPreloadType` or `TorqueBoltPreloadType`.
    #[must_use]
    pub const fn preload_type(&self) -> BoltPreloadTypes {
        self.preload_type
    }

    /// `preloadValue`: exactly as passed.
    #[must_use]
    pub const fn preload_value(&self) -> f64 {
        self.preload_value
    }

    /// `torqueCoefficient`: only meaningful for torque; always 0 for axial.
    #[must_use]
    pub const fn torque_coefficient(&self) -> f64 {
        self.torque_coefficient
    }
}

// -- ConnectorInput (§10.1, §10.3, §10.4) --------------------------------------

/// A connector input: the rigid-body and bolt properties in one struct with a
/// [`ConnectorTypes`] discriminator (the port models the two input classes as
/// one type, the same convention as [`crate::loads::LoadInput`]).
///
/// None of the input setters validates its argument: the shape checks are
/// deferred to `add` (§10.1), which rejects an invalid shape.
#[derive(Debug, Clone, PartialEq)]
pub struct ConnectorInput {
    kind: ConnectorTypes,
    /// The identity stamp: an input created for a different study fails with
    /// code 3 at `add` (§10.1).
    owner: OwnerId,
    // Rigid-body properties (§10.3).
    anchor_points: Vec<EntityRef>,
    dependent_entities: Vec<EntityRef>,
    rigid_sub_type: RigidConnectorTypes,
    fixed_translations: AxisMaskDefinition,
    fixed_rotations: AxisMaskDefinition,
    // Bolt properties (§10.4).
    bolt_head_location: Option<EntityRef>,
    nut_or_thread_location: Option<EntityRef>,
    definition: Option<BoltConnectorDefinition>,
    preload: Option<PreloadDefinition>,
    material_name: Option<String>,
    custom_material: Option<CustomMaterial>,
    material_overridden: bool,
}

impl ConnectorInput {
    /// An input of the given kind stamped with `owner`; the [`Connectors`]
    /// factories fill in the per-kind properties. The rigid subtype defaults
    /// to `RigidRigidConnectorType` and both masks default to fully fixed;
    /// the bolt properties start empty.
    #[must_use]
    pub const fn new(kind: ConnectorTypes, owner: OwnerId) -> Self {
        Self {
            kind,
            owner,
            anchor_points: Vec::new(),
            dependent_entities: Vec::new(),
            rigid_sub_type: RigidConnectorTypes::RigidRigidConnectorType,
            fixed_translations: AxisMaskDefinition::create(true, true, true),
            fixed_rotations: AxisMaskDefinition::create(true, true, true),
            bolt_head_location: None,
            nut_or_thread_location: None,
            definition: None,
            preload: None,
            material_name: None,
            custom_material: None,
            material_overridden: false,
        }
    }

    /// The input's connector type (`ConnectorInput`'s only documented member).
    #[must_use]
    pub const fn connector_type(&self) -> ConnectorTypes {
        self.kind
    }

    /// `anchorPoint` (rigid): only used by `add`; an invalid shape makes
    /// `add` fail.
    #[must_use]
    pub fn anchor_points(&self) -> &[EntityRef] {
        &self.anchor_points
    }

    /// `anchorPoint` set.
    pub fn set_anchor_points(&mut self, entities: Vec<EntityRef>) {
        self.anchor_points = entities;
    }

    /// `dependentEntities` (rigid): may be faces, edges or vertices; validated
    /// at `add`.
    #[must_use]
    pub fn dependent_entities(&self) -> &[EntityRef] {
        &self.dependent_entities
    }

    /// `dependentEntities` set.
    pub fn set_dependent_entities(&mut self, entities: Vec<EntityRef>) {
        self.dependent_entities = entities;
    }

    /// `subType` (rigid): defaults to `RigidRigidConnectorType`.
    #[must_use]
    pub const fn rigid_sub_type(&self) -> RigidConnectorTypes {
        self.rigid_sub_type
    }

    /// `subType` set; no validation at input time (§10.3 rejects `Unknown`
    /// on the connector, and `add` refuses it).
    pub const fn set_rigid_sub_type(&mut self, sub_type: RigidConnectorTypes) {
        self.rigid_sub_type = sub_type;
    }

    /// `fixedTranslations` (rigid): an `AxisMaskDefinition` snapshot; defaults
    /// to fully fixed.
    #[must_use]
    pub const fn fixed_translations(&self) -> AxisMaskDefinition {
        self.fixed_translations
    }

    /// `fixedTranslations` set.
    pub const fn set_fixed_translations(&mut self, mask: AxisMaskDefinition) {
        self.fixed_translations = mask;
    }

    /// `fixedRotations` (rigid): defaults to fully fixed.
    #[must_use]
    pub const fn fixed_rotations(&self) -> AxisMaskDefinition {
        self.fixed_rotations
    }

    /// `fixedRotations` set.
    pub const fn set_fixed_rotations(&mut self, mask: AxisMaskDefinition) {
        self.fixed_rotations = mask;
    }

    /// `boltHeadLocation` (bolt): validated at `add`.
    #[must_use]
    pub const fn bolt_head_location(&self) -> Option<EntityRef> {
        self.bolt_head_location
    }

    /// `boltHeadLocation` set.
    pub const fn set_bolt_head_location(&mut self, location: EntityRef) {
        self.bolt_head_location = Some(location);
    }

    /// `nutOrThreadLocation` (bolt): validated at `add` against the
    /// definition's subtype.
    #[must_use]
    pub const fn nut_or_thread_location(&self) -> Option<EntityRef> {
        self.nut_or_thread_location
    }

    /// `nutOrThreadLocation` set.
    pub const fn set_nut_or_thread_location(&mut self, location: EntityRef) {
        self.nut_or_thread_location = Some(location);
    }

    /// `definition` (bolt): never null on a factory-created input and
    /// replaceable until `add`.
    #[must_use]
    pub fn definition(&self) -> Option<&BoltConnectorDefinition> {
        self.definition.as_ref()
    }

    /// `definition` set (replaceable until `add`).
    pub fn set_definition(&mut self, definition: &BoltConnectorDefinition) {
        self.definition = Some(definition.clone());
    }

    /// `preload` (bolt): defaults to axial with value 0.
    #[must_use]
    pub fn preload(&self) -> Option<&PreloadDefinition> {
        self.preload.as_ref()
    }

    /// `preload` set.
    pub fn set_preload(&mut self, preload: &PreloadDefinition) {
        self.preload = Some(preload.clone());
    }

    /// `isMaterialOverridden`: true after [`ConnectorInput::assign_custom_material`],
    /// false after [`ConnectorInput::assign_material`] or when neither has
    /// been called.
    #[must_use]
    pub const fn is_material_overridden(&self) -> bool {
        self.material_overridden
    }

    /// `assignMaterial(material)`: stores the named material (the port models
    /// a material as a name string) and clears the override; an empty name
    /// returns false.
    pub fn assign_material(&mut self, name: &str) -> bool {
        if name.is_empty() {
            return false;
        }
        self.material_name = Some(name.to_string());
        self.custom_material = None;
        self.material_overridden = false;
        true
    }

    /// `assignCustomMaterial(elasticModulus, poissonsRatio,
    /// thermalExpansionCoefficient, density)`: every value must be > 0 (a
    /// non-positive or NaN value returns false and keeps the previous state).
    /// Units: E in kg/(cm*s^2) (1.0 = 100 Pa), nu dimensionless, alpha in
    /// 1/K, rho in kg/cm^3.
    pub fn assign_custom_material(
        &mut self,
        elastic_modulus: f64,
        poissons_ratio: f64,
        thermal_expansion_coefficient: f64,
        density: f64,
    ) -> bool {
        if !(is_positive(elastic_modulus)
            && is_positive(poissons_ratio)
            && is_positive(thermal_expansion_coefficient)
            && is_positive(density))
        {
            return false;
        }
        self.custom_material = Some(CustomMaterial(
            elastic_modulus,
            poissons_ratio,
            thermal_expansion_coefficient,
            density,
        ));
        self.material_name = None;
        self.material_overridden = true;
        true
    }
}

// -- the shape rules of §10.1 / §10.4 -------------------------------------------

/// §10.1: the bolt-head location shape — a closed circular edge shared by a
/// planar face and a cylindrical or conical face. A face is not accepted as
/// the selection itself. The port treats every circular edge as closed
/// (closedness is not tracked in the registry).
fn check_head_location(edge: EntityRef, registry: &EntityRegistry) -> Result<(), SimError> {
    if edge.kind != EntityKind::Edge {
        return Err(bad_api(
            "the bolt head location must be a closed circular edge; a face is not accepted as the selection",
        ));
    }
    if registry.curve_of(&edge) != Some(EdgeCurve::Circular) {
        return Err(bad_api("the bolt head location edge is not circular"));
    }
    let mut has_planar = false;
    let mut has_cylindrical_or_conical = false;
    for face in registry.faces_of_edge(edge) {
        match registry.surface_of(&face) {
            Some(FaceSurface::Planar) => has_planar = true,
            Some(FaceSurface::Cylindrical) | Some(FaceSurface::Conical) => {
                has_cylindrical_or_conical = true;
            }
            _ => {}
        }
    }
    if has_planar && has_cylindrical_or_conical {
        Ok(())
    } else {
        Err(bad_api(
            "the bolt head location edge is not shared by a planar face and a cylindrical or conical face",
        ))
    }
}

/// §10.1: the nut/thread location shape, fixed by the definition subtype —
/// `add()` rejects a mismatched pair. ThreadedHole: a closed concave
/// cylindrical face (the port accepts every cylindrical face; concavity is not
/// tracked). BoltWithNut: either a planar face or a closed circular edge
/// shaped like the head location.
fn check_nut_location(
    sub_type: BoltConnectorSubTypes,
    nut: EntityRef,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    match sub_type {
        BoltConnectorSubTypes::ThreadedHoleSubType => {
            if nut.kind == EntityKind::Face
                && registry.surface_of(&nut) == Some(FaceSurface::Cylindrical)
            {
                Ok(())
            } else {
                Err(bad_api(
                    "the threaded hole location must be a closed concave cylindrical face",
                ))
            }
        }
        BoltConnectorSubTypes::BoltWithNutSubType => {
            if nut.kind == EntityKind::Face
                && registry.surface_of(&nut) == Some(FaceSurface::Planar)
            {
                Ok(())
            } else if nut.kind == EntityKind::Edge {
                check_head_location(nut, registry)
            } else {
                Err(bad_api(
                    "the nut location must be a planar face or a head-shaped circular edge",
                ))
            }
        }
        BoltConnectorSubTypes::UnknownBoltConnectorSubType => Err(bad_api(
            "the definition subtype is unknown; it fixes the accepted nut/thread shape",
        )),
    }
}

/// The effective value of an OptionalDouble member: the held value when set,
/// `inferred` when empty (`OptionalDouble::value` only fails on an empty
/// instance, which is exactly the infer case).
fn effective(member: &OptionalDouble, inferred: f64) -> f64 {
    member.value().unwrap_or(inferred)
}

/// §10.4 / U-13 b: the definition-assignment checks of the ThreadedHole
/// subtype. Inference runs against the thread face's recorded engagement
/// range: a face without one cannot be inferred from and the assignment fails
/// with code 3. Both inferred dimensions equal the far end of the range (the
/// port fixture documented in the module notes). The resulting pair is checked
/// again: the usable thread length must not exceed the (given or inferred)
/// length, and the thread [0, usable] must overlap the engagement range
/// [start, end].
fn check_threaded_hole_definition(
    definition: &BoltConnectorDefinition,
    thread_location: EntityRef,
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    let (start, end) = registry.thread_engagement(thread_location).ok_or_else(|| {
        bad_api(
            "the thread location has no recorded engagement range; the definition cannot be inferred",
        )
    })?;
    let length = effective(definition.length(), end);
    let usable = effective(definition.usable_thread_length(), end);
    // !(usable <= length): the comparison is false when either side is NaN.
    if usable > length || usable.is_nan() || length.is_nan() {
        return Err(bad_api(
            "the usable thread length exceeds the (given or inferred) length",
        ));
    }
    // The thread spans [0, usable] from the head plane; the engagement range
    // is [start, end] along the bolt axis. Zero-length contact does not count.
    // f64::min propagates NaN and f64::max ignores it, so the NaN case is the
    // thread end alone.
    let thread_end = usable.min(end);
    let engagement_start = start.max(0.0);
    if thread_end <= engagement_start || thread_end.is_nan() {
        return Err(bad_api(
            "the thread does not overlap the hole's engagement range",
        ));
    }
    Ok(())
}

// -- Connector (§10.2 - §10.4) ---------------------------------------------------

/// A connector: rigid-body or bolt, discriminated by [`Connector::connector_type`]
/// (the port models the `Connector` base and its two subclasses as one type).
///
/// The bolt members are `None` on a rigid connector and the rigid members
/// empty on a bolt connector; calling a member of the wrong kind fails with
/// code 3 where a failure is documented.
#[derive(Debug, Clone)]
pub struct Connector {
    pub(crate) kind: ConnectorTypes,
    pub(crate) name: String,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
    /// The union of the primary and secondary sets (§10.2 `entities`).
    pub(crate) entities: Vec<EntityRef>,
    // Rigid-body members (§10.3).
    pub(crate) anchor_points: Vec<EntityRef>,
    pub(crate) dependent_entities: Vec<EntityRef>,
    pub(crate) rigid_sub_type: RigidConnectorTypes,
    pub(crate) fixed_translations: AxisMaskDefinition,
    pub(crate) fixed_rotations: AxisMaskDefinition,
    // Bolt members (§10.4).
    pub(crate) bolt_head_location: Option<EntityRef>,
    pub(crate) nut_or_thread_location: Option<EntityRef>,
    pub(crate) definition: Option<BoltConnectorDefinition>,
    pub(crate) preload: Option<PreloadDefinition>,
    pub(crate) material_name: Option<String>,
    pub(crate) custom_material: Option<CustomMaterial>,
    pub(crate) material_overridden: bool,
}

impl Connector {
    /// `type` (§10.2): the connector kind.
    #[must_use]
    pub const fn connector_type(&self) -> ConnectorTypes {
        self.kind
    }

    /// `name`: renames are read back verbatim.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `name` set: an empty name fails with code 3 (the shared name rule of
    /// §1.2); a deleted connector fails with code 4.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the connector name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `isSuppressed` (§10.2): a suppressed connector is left out of solving
    /// and reports `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; returns false if unsupported — no connector kind is
    /// documented as unsupported, so the port returns true.
    pub fn set_suppressed(&mut self, suppressed: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.suppressed = suppressed;
        Ok(true)
    }

    /// `isVisible`.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// `isVisible` set; a deleted connector fails with code 4.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// `entities` (§10.2): the union of the primary and secondary sets — the
    /// anchors and dependents for a rigid connector, the head and nut/thread
    /// locations for a bolt connector.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `healthStatus` (§1.2): suppressed → `ExcludedHealthStatus`, otherwise
    /// the re-resolution of the connector's entities.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> HealthStatuses {
        object_health(&self.entities, registry, self.suppressed)
    }

    /// `deleteMe()`: every connector can be deleted; a second call fails with
    /// code 4, and every setter on the deleted connector fails with code 4.
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.deleted = true;
        Ok(true)
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the connector has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- rigid-body members (§10.3) -----------------------------------------

    /// `anchorPoint`: read-only; the selection is fixed once the connector is
    /// created.
    #[must_use]
    pub fn anchor_point(&self) -> &[EntityRef] {
        &self.anchor_points
    }

    /// `dependentEntities`: read-only.
    #[must_use]
    pub fn dependent_entities(&self) -> &[EntityRef] {
        &self.dependent_entities
    }

    /// `subType`: `RigidRigidConnectorType` means the sides move together
    /// rigidly; `InterpolationRigidConnectorType` means the secondary side's
    /// motion is interpolated.
    #[must_use]
    pub const fn sub_type(&self) -> RigidConnectorTypes {
        self.rigid_sub_type
    }

    /// `subType` set: `UnknownRigidConnectorType` fails with code 3, and
    /// switching an existing connector to `InterpolationRigidConnectorType`
    /// is refused with code 3 (the reference test refused it; the
    /// interpolation subtype is only selectable on the input before `add`).
    /// Setting the subtype a connector already has is a no-op success.
    pub fn set_sub_type(&mut self, sub_type: RigidConnectorTypes) -> Result<bool, SimError> {
        self.not_deleted()?;
        if sub_type == RigidConnectorTypes::UnknownRigidConnectorType {
            return Err(bad_api("the rigid connector subtype is unknown"));
        }
        if sub_type == RigidConnectorTypes::InterpolationRigidConnectorType
            && self.rigid_sub_type != RigidConnectorTypes::InterpolationRigidConnectorType
        {
            return Err(bad_api(
                "switching an existing connector to the interpolation subtype is refused",
            ));
        }
        self.rigid_sub_type = sub_type;
        Ok(true)
    }

    /// `fixedTranslations`: an `AxisMaskDefinition` snapshot.
    #[must_use]
    pub const fn fixed_translations(&self) -> AxisMaskDefinition {
        self.fixed_translations
    }

    /// `fixedTranslations` set: null fails with code 3. There is no
    /// "at least one" rule (U-13 a): an all-false mask is legal and reads
    /// back all-false.
    pub fn set_fixed_translations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(mask) = mask else {
            return Err(bad_api("the fixed translation mask is null"));
        };
        self.fixed_translations = mask;
        Ok(true)
    }

    /// `fixedRotations`: an `AxisMaskDefinition` snapshot.
    #[must_use]
    pub const fn fixed_rotations(&self) -> AxisMaskDefinition {
        self.fixed_rotations
    }

    /// `fixedRotations` set: null fails with code 3; an all-false mask is
    /// legal (U-13 a).
    pub fn set_fixed_rotations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(mask) = mask else {
            return Err(bad_api("the fixed rotation mask is null"));
        };
        self.fixed_rotations = mask;
        Ok(true)
    }

    // -- bolt members (§10.4) -------------------------------------------------

    /// `boltHeadLocation`: get only; it changes only through
    /// [`Connector::redefine`].
    #[must_use]
    pub const fn bolt_head_location(&self) -> Option<EntityRef> {
        self.bolt_head_location
    }

    /// `nutOrThreadLocation`: get only and fixed.
    #[must_use]
    pub const fn nut_or_thread_location(&self) -> Option<EntityRef> {
        self.nut_or_thread_location
    }

    /// `definition` (bolt): the stored snapshot.
    #[must_use]
    pub fn definition(&self) -> Option<&BoltConnectorDefinition> {
        self.definition.as_ref()
    }

    /// `definition` set: the assigned definition's subtype **must equal** the
    /// current one, otherwise set returns false (changing the subtype requires
    /// [`Connector::redefine`]). A ThreadedHole assignment runs the inference
    /// checks of U-13 b and fails with code 3 when they fail.
    pub fn set_definition(
        &mut self,
        definition: &BoltConnectorDefinition,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let current = self
            .definition
            .as_ref()
            .ok_or_else(|| bad_api("the connector has no bolt definition"))?;
        if definition.sub_type() != current.sub_type() {
            return Ok(false);
        }
        if definition.sub_type() == BoltConnectorSubTypes::ThreadedHoleSubType {
            let thread = self
                .nut_or_thread_location
                .ok_or_else(|| bad_api("the connector has no thread location"))?;
            check_threaded_hole_definition(definition, thread, registry)?;
        }
        self.definition = Some(definition.clone());
        Ok(true)
    }

    /// `preload`: the stored snapshot (a bolt connector defaults to axial
    /// with value 0).
    #[must_use]
    pub fn preload(&self) -> Option<&PreloadDefinition> {
        self.preload.as_ref()
    }

    /// `preload` set as a snapshot; no failure is documented beyond the
    /// deleted object.
    pub fn set_preload(&mut self, preload: &PreloadDefinition) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.preload = Some(preload.clone());
        Ok(true)
    }

    /// `isMaterialOverridden`: true after [`Connector::assign_custom_material`],
    /// false after [`Connector::assign_material`] or when neither has been
    /// called. The UI's override checkbox writes it too.
    #[must_use]
    pub const fn is_material_overridden(&self) -> bool {
        self.material_overridden
    }

    /// `assignMaterial(material)`: sets a named material (the port models a
    /// material as a name string) and makes `isMaterialOverridden` false; it
    /// works in either state. An empty name returns false.
    pub fn assign_material(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Ok(false);
        }
        self.material_name = Some(name.to_string());
        self.custom_material = None;
        self.material_overridden = false;
        Ok(true)
    }

    /// `assignCustomMaterial(E, nu, alpha, rho)`: makes
    /// `isMaterialOverridden` true; every value must be > 0 (a non-positive or
    /// NaN value returns false and keeps the previous state). Same unit rules
    /// as the input.
    pub fn assign_custom_material(
        &mut self,
        elastic_modulus: f64,
        poissons_ratio: f64,
        thermal_expansion_coefficient: f64,
        density: f64,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !(is_positive(elastic_modulus)
            && is_positive(poissons_ratio)
            && is_positive(thermal_expansion_coefficient)
            && is_positive(density))
        {
            return Ok(false);
        }
        self.custom_material = Some(CustomMaterial(
            elastic_modulus,
            poissons_ratio,
            thermal_expansion_coefficient,
            density,
        ));
        self.material_name = None;
        self.material_overridden = true;
        Ok(true)
    }

    /// `material()`: the explicitly assigned material name, or the design-body
    /// material resolved at the bolt head; null when overridden. The port has
    /// no material library, so a named material resolves to itself (the
    /// documented raise — a library that is not installed — has no path), and
    /// with nothing assigned the port reports null (no design body is modeled).
    #[must_use]
    pub fn material(&self) -> Option<String> {
        if self.material_overridden {
            return None;
        }
        self.material_name.clone()
    }

    /// `elasticModulus`: the override value when overridden; the port reports
    /// null when not overridden (no design-body material to resolve from).
    #[must_use]
    pub fn elastic_modulus(&self) -> Option<f64> {
        self.custom_material.map(|m| m.0)
    }

    /// `poissonsRatio`: see [`Connector::elastic_modulus`].
    #[must_use]
    pub fn poissons_ratio(&self) -> Option<f64> {
        self.custom_material.map(|m| m.1)
    }

    /// `thermalExpansionCoefficient`: see [`Connector::elastic_modulus`].
    #[must_use]
    pub fn thermal_expansion_coefficient(&self) -> Option<f64> {
        self.custom_material.map(|m| m.2)
    }

    /// `density`: see [`Connector::elastic_modulus`].
    #[must_use]
    pub fn density(&self) -> Option<f64> {
        self.custom_material.map(|m| m.3)
    }

    /// `redefine(boltHeadLocation, nutOrThreadLocation, definition)` → bool:
    /// replaces the geometry and definition together, which is the only way to
    /// change the subtype, and keeps the preload and the material choice (with
    /// the material not overridden it is resolved again from the new head
    /// location; the port has no design-body material, so nothing changes).
    /// Returns false when a check fails: the port's non-null types make a null
    /// argument inexpressible, so only the shape and inference failures produce
    /// false. A failed redefine keeps the previous geometry.
    pub fn redefine(
        &mut self,
        bolt_head_location: EntityRef,
        nut_or_thread_location: EntityRef,
        definition: &BoltConnectorDefinition,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if self.kind != ConnectorTypes::BoltConnectorType {
            return Err(bad_api("only a bolt connector can be redefined"));
        }
        if check_head_location(bolt_head_location, registry).is_err() {
            return Ok(false);
        }
        if check_nut_location(definition.sub_type(), nut_or_thread_location, registry).is_err() {
            return Ok(false);
        }
        if definition.sub_type() == BoltConnectorSubTypes::ThreadedHoleSubType
            && check_threaded_hole_definition(definition, nut_or_thread_location, registry).is_err()
        {
            return Ok(false);
        }
        self.bolt_head_location = Some(bolt_head_location);
        self.nut_or_thread_location = Some(nut_or_thread_location);
        self.entities = vec![bolt_head_location, nut_or_thread_location];
        self.definition = Some(definition.clone());
        Ok(true)
    }
}

// -- Connectors (§10.1) ----------------------------------------------------------

/// The English class word of a connector kind, used for the port's default
/// connector names (the spec does not fix them; see the module notes) and for
/// error messages.
#[must_use]
pub const fn connector_kind_label(kind: ConnectorTypes) -> &'static str {
    match kind {
        ConnectorTypes::UnknownConnectorType => "Connector",
        ConnectorTypes::RigidBodyConnectorType => "RigidBodyConnector",
        ConnectorTypes::BoltConnectorType => "BoltConnector",
    }
}

/// The per-study connector collection (§10.1): the rigid-body plus bolt
/// connectors of a study.
#[derive(Debug, Clone)]
pub struct Connectors {
    pub(crate) items: Vec<Connector>,
    pub(crate) owner: OwnerId,
    pub(crate) model: u32,
    pub(crate) deleted: bool,
    pub(crate) name_counters: BTreeMap<u32, u32>,
}

impl Connectors {
    /// A collection over a study's model; `owner` stamps the inputs the
    /// factories create.
    #[must_use]
    pub const fn new(owner: OwnerId, model: u32) -> Self {
        Self {
            items: Vec::new(),
            owner,
            model,
            deleted: false,
            name_counters: BTreeMap::new(),
        }
    }

    /// The live (not deleted) connectors; `count`, `item` and `itemByName` see
    /// only these — a deleted connector is no longer found.
    fn live(&self) -> impl Iterator<Item = &Connector> {
        self.items.iter().filter(|c| !c.deleted)
    }

    /// `count`: the number of rigid-body plus bolt connectors.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().count()
    }

    /// `item(index)`: **raises** (code 3) when the index is out of range —
    /// this differs from most collections.
    pub fn item(&self, index: usize) -> Result<&Connector, SimError> {
        self.not_deleted()?;
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: case-sensitive, first match; null without an error
    /// when not found; an empty name fails with code 3 (the shared name rule
    /// of §1.2).
    pub fn item_by_name(&self, name: &str) -> Result<Option<&Connector>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(self.live().find(|c| c.name() == name))
    }

    /// The stored connectors including deleted ones (the persistence view).
    #[must_use]
    pub fn items(&self) -> &[Connector] {
        &self.items
    }

    /// The stored connectors including deleted ones, mutably (edit access).
    pub fn items_mut(&mut self) -> &mut [Connector] {
        &mut self.items
    }

    /// Marks the collection deleted (its study was deleted); every call fails
    /// with code 4 afterwards (§5.1).
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the connector collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- the input factories (§10.1) ------------------------------------------

    /// `createRigidBodyConnectorInput(anchorPoint[], dependentEntities[])`:
    /// returns null if **either list is empty**. The new input's subtype
    /// defaults to `RigidRigidConnectorType` and both masks default to fully
    /// fixed. Shape checks are deferred to [`Connectors::add`].
    #[must_use]
    pub fn create_rigid_body_connector_input(
        &self,
        anchor_point: Vec<EntityRef>,
        dependent_entities: Vec<EntityRef>,
    ) -> Option<ConnectorInput> {
        if anchor_point.is_empty() || dependent_entities.is_empty() {
            return None;
        }
        let mut input = ConnectorInput::new(ConnectorTypes::RigidBodyConnectorType, self.owner);
        input.anchor_points = anchor_point;
        input.dependent_entities = dependent_entities;
        Some(input)
    }

    /// `createBoltConnectorInput(boltHeadLocation, nutOrThreadLocation,
    /// definition)`: returns null if creation fails — in the port the only
    /// failure is a null definition. The new input's preload defaults to axial
    /// with value 0. Shape checks are deferred to [`Connectors::add`].
    #[must_use]
    pub fn create_bolt_connector_input(
        &self,
        bolt_head_location: EntityRef,
        nut_or_thread_location: EntityRef,
        definition: Option<BoltConnectorDefinition>,
    ) -> Option<ConnectorInput> {
        let definition = definition?;
        let mut input = ConnectorInput::new(ConnectorTypes::BoltConnectorType, self.owner);
        input.bolt_head_location = Some(bolt_head_location);
        input.nut_or_thread_location = Some(nut_or_thread_location);
        input.definition = Some(definition);
        input.preload = Some(PreloadDefinition {
            preload_type: BoltPreloadTypes::AxialBoltPreloadType,
            preload_value: 0.0,
            torque_coefficient: 0.0,
        });
        Some(input)
    }

    // -- add --------------------------------------------------------------------

    /// `add(input)`: returns the new connector (cast by `type`). Fails with
    /// code 3 when: the input is null; the input belongs to a different study;
    /// the input's type is unsupported; an entity is rejected by validation
    /// (geometry from another model, the wrong kind for the member, an empty
    /// list); a bolt shape check fails (§10.1); or the ThreadedHole inference
    /// and overlap checks fail (U-13 b).
    pub fn add(
        &mut self,
        input: Option<&ConnectorInput>,
        registry: &EntityRegistry,
    ) -> Result<&Connector, SimError> {
        self.not_deleted()?;
        let Some(input) = input else {
            return Err(bad_api("the connector input is null"));
        };
        if input.owner != self.owner {
            return Err(bad_api("the connector input belongs to a different study"));
        }
        match input.connector_type() {
            ConnectorTypes::RigidBodyConnectorType => self.add_rigid(input, registry),
            ConnectorTypes::BoltConnectorType => self.add_bolt(input, registry),
            ConnectorTypes::UnknownConnectorType => Err(bad_api(
                "the input's type is unsupported; only rigid-body and bolt connectors are supported",
            )),
        }
    }

    /// The rigid-body add: the anchor list must be vertices only and the
    /// dependents may be faces, edges or vertices; every entity must resolve
    /// in this study's model.
    fn add_rigid(
        &mut self,
        input: &ConnectorInput,
        registry: &EntityRegistry,
    ) -> Result<&Connector, SimError> {
        if input.rigid_sub_type() == RigidConnectorTypes::UnknownRigidConnectorType {
            return Err(bad_api("the rigid connector subtype is unknown"));
        }
        let anchors = &input.anchor_points;
        if anchors.is_empty() {
            return Err(bad_api("the anchor list is empty"));
        }
        for a in anchors {
            if a.kind != EntityKind::Vertex {
                return Err(bad_api(
                    "the rigid connector anchor list must be vertices only",
                ));
            }
            if registry.model_of(a.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        let dependents = &input.dependent_entities;
        if dependents.is_empty() {
            return Err(bad_api("the dependent entity list is empty"));
        }
        for d in dependents {
            if !matches!(
                d.kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
            ) {
                return Err(bad_api(
                    "the rigid connector dependents may be faces, edges or vertices",
                ));
            }
            if registry.model_of(d.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        let mut entities = anchors.clone();
        entities.extend_from_slice(dependents);
        let name = self.next_default_name(input.connector_type());
        let connector = Connector {
            kind: input.connector_type(),
            name,
            suppressed: false,
            visible: true,
            deleted: false,
            entities,
            anchor_points: anchors.clone(),
            dependent_entities: dependents.clone(),
            rigid_sub_type: input.rigid_sub_type(),
            fixed_translations: input.fixed_translations(),
            fixed_rotations: input.fixed_rotations(),
            bolt_head_location: None,
            nut_or_thread_location: None,
            definition: None,
            preload: None,
            material_name: None,
            custom_material: None,
            material_overridden: false,
        };
        self.items.push(connector);
        Ok(&self.items[self.items.len() - 1])
    }

    /// The bolt add: the head location shape, the nut/thread shape fixed by
    /// the definition subtype, and the ThreadedHole inference checks (§10.1,
    /// §10.4, U-13 b); both locations must resolve in this study's model.
    fn add_bolt(
        &mut self,
        input: &ConnectorInput,
        registry: &EntityRegistry,
    ) -> Result<&Connector, SimError> {
        let head = input
            .bolt_head_location()
            .ok_or_else(|| bad_api("the bolt head location is null"))?;
        let nut = input
            .nut_or_thread_location()
            .ok_or_else(|| bad_api("the nut or thread location is null"))?;
        for r in [head, nut] {
            if registry.model_of(r.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        let definition = input
            .definition()
            .ok_or_else(|| bad_api("the bolt definition is null"))?;
        check_head_location(head, registry)?;
        // The definition's subtype fixes which nut/thread shape is accepted,
        // and add() rejects a mismatched pair.
        check_nut_location(definition.sub_type(), nut, registry)?;
        if definition.sub_type() == BoltConnectorSubTypes::ThreadedHoleSubType {
            check_threaded_hole_definition(definition, nut, registry)?;
        }
        let name = self.next_default_name(input.connector_type());
        // The spec default: axial preload with value 0 (a factory-created
        // input always holds it; the fallback only covers a directly built
        // input).
        let preload = input.preload().cloned().unwrap_or(PreloadDefinition {
            preload_type: BoltPreloadTypes::AxialBoltPreloadType,
            preload_value: 0.0,
            torque_coefficient: 0.0,
        });
        let connector = Connector {
            kind: input.connector_type(),
            name,
            suppressed: false,
            visible: true,
            deleted: false,
            entities: vec![head, nut],
            anchor_points: Vec::new(),
            dependent_entities: Vec::new(),
            rigid_sub_type: RigidConnectorTypes::UnknownRigidConnectorType,
            fixed_translations: AxisMaskDefinition::create(true, true, true),
            fixed_rotations: AxisMaskDefinition::create(true, true, true),
            bolt_head_location: Some(head),
            nut_or_thread_location: Some(nut),
            definition: Some(definition.clone()),
            preload: Some(preload),
            material_name: input.material_name.clone(),
            custom_material: input.custom_material,
            material_overridden: input.material_overridden,
        };
        self.items.push(connector);
        Ok(&self.items[self.items.len() - 1])
    }

    /// The next default name of a kind: the kind's class word followed by the
    /// collection's running number for that kind. The spec does not fix default
    /// connector names; this is the port's documented fixture (see
    /// [`connector_kind_label`]).
    fn next_default_name(&mut self, kind: ConnectorTypes) -> String {
        let counter = self.name_counters.entry(kind as u32).or_insert(0);
        *counter += 1;
        format!("{}{counter}", connector_kind_label(kind))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MODEL: u32 = 7;

    /// A rigid fixture: a body with two vertices, a planar face and a linear
    /// edge.
    fn rigid_fixture() -> (EntityRegistry, u32, Vec<EntityRef>, Vec<EntityRef>) {
        let mut registry = EntityRegistry::new();
        let body = registry.add_body_in_model(MODEL);
        let v1 = registry.add_entity(body, EntityKind::Vertex).unwrap();
        let v2 = registry.add_entity(body, EntityKind::Vertex).unwrap();
        let face = registry
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        let edge = registry
            .add_edge_with_curve(body, EdgeCurve::Linear)
            .unwrap();
        (registry, body, vec![v1, v2], vec![face, edge])
    }

    /// A bolt fixture: a body whose head is a circular edge shared by a planar
    /// face and a cylindrical face, plus a separate cylindrical face recording
    /// the given thread engagement range (`None` records none).
    fn bolt_fixture(
        engagement: Option<(f64, f64)>,
    ) -> (EntityRegistry, EntityRef, EntityRef, EntityRef, EntityRef) {
        let mut registry = EntityRegistry::new();
        let body = registry.add_body_in_model(MODEL);
        let head = registry
            .add_edge_with_curve(body, EdgeCurve::Circular)
            .unwrap();
        let planar = registry
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        let shaft = registry
            .add_face_with_surface(body, FaceSurface::Cylindrical)
            .unwrap();
        registry.link_edge_face(head, planar);
        registry.link_edge_face(head, shaft);
        let thread = registry
            .add_face_with_surface(body, FaceSurface::Cylindrical)
            .unwrap();
        if let Some((start, end)) = engagement {
            registry.set_thread_engagement(thread, start, end);
        }
        (registry, head, thread, planar, shaft)
    }

    // -- the definition factories (§10.4) ----------------------------------------

    #[test]
    fn bolt_with_nut_factory_rules() {
        let def = BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, None, None).unwrap();
        assert_eq!(def.sub_type(), BoltConnectorSubTypes::BoltWithNutSubType);
        assert_eq!(def.diameter(), 0.5);
        assert!(!def.head_washer_height().has_value());
        assert!(!def.nut_washer_height().has_value());
        // Only the ThreadedHole subtype carries length / usable thread.
        assert!(!def.length().has_value());
        assert!(!def.usable_thread_length().has_value());

        // diameter 0 infers; washers must be > 0 when set.
        let inferred =
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.0, None, Some(0.25)).unwrap();
        assert_eq!(inferred.diameter(), 0.0);
        assert_eq!(inferred.nut_washer_height().value().unwrap(), 0.25);
        assert!(
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, Some(0.1), Some(0.2))
                .is_some()
        );
        assert!(BoltConnectorDefinition::create_bolt_with_nut_subtype(-0.5, None, None).is_none());
        assert!(
            BoltConnectorDefinition::create_bolt_with_nut_subtype(f64::NAN, None, None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, Some(0.0), None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, None, Some(-1.0)).is_none()
        );
    }

    #[test]
    fn threaded_hole_factory_rules() {
        // Both given: the order check applies (length >= usable).
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        assert_eq!(def.sub_type(), BoltConnectorSubTypes::ThreadedHoleSubType);
        assert_eq!(def.length().value().unwrap(), 10.0);
        assert_eq!(def.usable_thread_length().value().unwrap(), 8.0);
        // ThreadedHole never carries a nut washer.
        assert!(!def.nut_washer_height().has_value());

        // 0 means infer; the order check applies only when both are non-zero.
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.0, 0.0, 5.0, None).is_some()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.0, 6.0, 0.0, None).is_some()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.0, 0.0, 0.0, None).is_some()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 5.0, 7.0, None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 0.0, 7.0, None).is_some()
        );

        // Negative and NaN arguments.
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(-1.0, 5.0, 3.0, None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, -5.0, 3.0, None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 5.0, -3.0, None).is_none()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, f64::NAN, 3.0, None)
                .is_none()
        );
        // The head washer is allowed for both subtypes and must be > 0 when set.
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, Some(0.2))
                .is_some()
        );
        assert!(
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, Some(0.0))
                .is_none()
        );
    }

    #[test]
    fn preload_factory_rules() {
        // Axial: finite only; negative and zero allowed; the coefficient is 0.
        let axial = PreloadDefinition::create_axial_preload(-5.0).unwrap();
        assert_eq!(axial.preload_type(), BoltPreloadTypes::AxialBoltPreloadType);
        assert_eq!(axial.preload_value(), -5.0);
        assert_eq!(axial.torque_coefficient(), 0.0);
        assert!(PreloadDefinition::create_axial_preload(0.0).is_some());
        assert!(PreloadDefinition::create_axial_preload(f64::NAN).is_none());
        assert!(PreloadDefinition::create_axial_preload(f64::INFINITY).is_none());

        // Torque: finite value and coefficient > 0.
        let torque = PreloadDefinition::create_torque_preload(250.0, 0.2).unwrap();
        assert_eq!(
            torque.preload_type(),
            BoltPreloadTypes::TorqueBoltPreloadType
        );
        assert_eq!(torque.preload_value(), 250.0);
        assert_eq!(torque.torque_coefficient(), 0.2);
        assert!(PreloadDefinition::create_torque_preload(250.0, 0.0).is_none());
        assert!(PreloadDefinition::create_torque_preload(250.0, -0.1).is_none());
        assert!(PreloadDefinition::create_torque_preload(f64::NAN, 0.2).is_none());
        assert!(PreloadDefinition::create_torque_preload(f64::INFINITY, 0.2).is_none());
    }

    // -- the input factories (§10.1) ----------------------------------------------

    #[test]
    fn rigid_input_factory_defaults_and_empty_lists() {
        let connectors = Connectors::new(OwnerId(1), MODEL);
        let anchors = vec![EntityRef::entity(1, 1, EntityKind::Vertex)];
        let dependents = vec![EntityRef::entity(1, 2, EntityKind::Face)];

        // Null when either list is empty.
        assert!(
            connectors
                .create_rigid_body_connector_input(vec![], dependents.clone())
                .is_none()
        );
        assert!(
            connectors
                .create_rigid_body_connector_input(anchors.clone(), vec![])
                .is_none()
        );

        let input = connectors
            .create_rigid_body_connector_input(anchors.clone(), dependents.clone())
            .unwrap();
        assert_eq!(
            input.connector_type(),
            ConnectorTypes::RigidBodyConnectorType
        );
        assert_eq!(input.anchor_points(), anchors.as_slice());
        assert_eq!(input.dependent_entities(), dependents.as_slice());
        // The subtype defaults to RigidRigid and both masks to fully fixed.
        assert_eq!(
            input.rigid_sub_type(),
            RigidConnectorTypes::RigidRigidConnectorType
        );
        assert_eq!(input.fixed_translations().flags(), [true, true, true]);
        assert_eq!(input.fixed_rotations().flags(), [true, true, true]);
        // The bolt properties start empty.
        assert_eq!(input.bolt_head_location(), None);
        assert!(input.definition().is_none());
        assert!(input.preload().is_none());
        assert!(!input.is_material_overridden());
    }

    #[test]
    fn bolt_input_factory_needs_definition_and_defaults_preload() {
        let connectors = Connectors::new(OwnerId(1), MODEL);
        let head = EntityRef::entity(1, 1, EntityKind::Edge);
        let nut = EntityRef::entity(1, 2, EntityKind::Face);
        let def = BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None);

        // A null definition makes creation fail.
        assert!(
            connectors
                .create_bolt_connector_input(head, nut, None)
                .is_none()
        );

        let input = connectors
            .create_bolt_connector_input(head, nut, def)
            .unwrap();
        assert_eq!(input.connector_type(), ConnectorTypes::BoltConnectorType);
        assert_eq!(input.bolt_head_location(), Some(head));
        assert_eq!(input.nut_or_thread_location(), Some(nut));
        // The preload defaults to axial with value 0.
        let preload = input.preload().unwrap();
        assert_eq!(
            preload.preload_type(),
            BoltPreloadTypes::AxialBoltPreloadType
        );
        assert_eq!(preload.preload_value(), 0.0);
        assert_eq!(preload.torque_coefficient(), 0.0);
        assert!(!input.is_material_overridden());
    }

    // -- rigid add (§10.3) ---------------------------------------------------------

    #[test]
    fn add_rigid_connector_stores_snapshots() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors.clone(), dependents.clone())
            .unwrap();

        let connector = connectors.add(Some(&input), &registry).unwrap().clone();
        assert_eq!(
            connector.connector_type(),
            ConnectorTypes::RigidBodyConnectorType
        );
        assert_eq!(connector.name(), "RigidBodyConnector1");
        assert_eq!(connectors.count(), 1);
        // entities is the union of the primary and secondary sets.
        assert_eq!(connector.entities().len(), 4);
        // The selection is fixed once the connector is created.
        assert_eq!(connector.anchor_point(), anchors.as_slice());
        assert_eq!(connector.dependent_entities(), dependents.as_slice());
        // The masks are snapshots of the input's defaults.
        assert_eq!(connector.fixed_translations().flags(), [true, true, true]);
        assert_eq!(connector.fixed_rotations().flags(), [true, true, true]);
        assert_eq!(
            connector.sub_type(),
            RigidConnectorTypes::RigidRigidConnectorType
        );
        // The bolt members are empty on a rigid connector.
        assert_eq!(connector.bolt_head_location(), None);
        assert!(connector.definition().is_none());

        // A second add gets the next running number of the kind.
        let input2 = connectors
            .create_rigid_body_connector_input(vec![anchors[0]], dependents[..1].to_vec())
            .unwrap();
        let second = connectors.add(Some(&input2), &registry).unwrap().clone();
        assert_eq!(second.name(), "RigidBodyConnector2");
        assert_eq!(connectors.count(), 2);
    }

    #[test]
    fn add_rigid_rejects_bad_shapes_and_foreign_inputs() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (mut registry, body, anchors, dependents) = rigid_fixture();
        let bad = ErrorCode::BadApiCall;

        // A null input fails.
        assert_eq!(connectors.add(None, &registry).unwrap_err().code(), bad);

        // An input stamped for another study fails.
        let other = Connectors::new(OwnerId(2), MODEL)
            .create_rigid_body_connector_input(anchors.clone(), dependents.clone())
            .unwrap();
        let err = connectors.add(Some(&other), &registry).unwrap_err();
        assert_eq!(err.code(), bad);
        assert!(err.message().contains("different study"));

        // An unsupported input type fails.
        let unknown = ConnectorInput::new(ConnectorTypes::UnknownConnectorType, OwnerId(1));
        assert_eq!(
            connectors
                .add(Some(&unknown), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // The anchor list must be vertices only: a face anchor fails.
        let face_anchor = connectors
            .create_rigid_body_connector_input(vec![dependents[0]], dependents.clone())
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&face_anchor), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // Dependents may be faces, edges or vertices — a whole body is refused.
        let body_dependent = connectors
            .create_rigid_body_connector_input(anchors.clone(), vec![EntityRef::body(body)])
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&body_dependent), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // Geometry from another model does not resolve in this study.
        let foreign_body = registry.add_body_in_model(MODEL + 100);
        let foreign_vertex = registry
            .add_entity(foreign_body, EntityKind::Vertex)
            .unwrap();
        let foreign = connectors
            .create_rigid_body_connector_input(vec![foreign_vertex], dependents.clone())
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&foreign), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // An emptied list after creation fails at add.
        let mut emptied = connectors
            .create_rigid_body_connector_input(anchors.clone(), dependents.clone())
            .unwrap();
        emptied.set_anchor_points(vec![]);
        assert_eq!(
            connectors
                .add(Some(&emptied), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // An unknown rigid subtype on the input fails at add.
        let mut unknown_sub = connectors
            .create_rigid_body_connector_input(anchors.clone(), dependents.clone())
            .unwrap();
        unknown_sub.set_rigid_sub_type(RigidConnectorTypes::UnknownRigidConnectorType);
        assert_eq!(
            connectors
                .add(Some(&unknown_sub), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // The valid fixture still adds after all the rejections.
        let good = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        assert!(connectors.add(Some(&good), &registry).is_ok());
    }

    // -- rigid members (§10.3) ------------------------------------------------------

    #[test]
    fn rigid_sub_type_rules() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (mut registry, body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // Unknown is rejected.
        assert_eq!(
            connector
                .set_sub_type(RigidConnectorTypes::UnknownRigidConnectorType)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // Switching an existing connector to Interpolation is refused (the
        // reference fixture refused it).
        assert_eq!(
            connector
                .set_sub_type(RigidConnectorTypes::InterpolationRigidConnectorType)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // Setting the subtype the connector already has is a no-op success.
        assert!(
            connector
                .set_sub_type(RigidConnectorTypes::RigidRigidConnectorType)
                .is_ok()
        );
        assert_eq!(
            connector.sub_type(),
            RigidConnectorTypes::RigidRigidConnectorType
        );

        // An input may select Interpolation before add; switching back to
        // Rigid on the existing connector is allowed.
        let v3 = registry.add_entity(body, EntityKind::Vertex).unwrap();
        let face2 = registry
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        let mut input2 = connectors
            .create_rigid_body_connector_input(vec![v3], vec![face2])
            .unwrap();
        input2.set_rigid_sub_type(RigidConnectorTypes::InterpolationRigidConnectorType);
        connectors.add(Some(&input2), &registry).unwrap();
        let interpolation = &mut connectors.items_mut()[1];
        assert_eq!(
            interpolation.sub_type(),
            RigidConnectorTypes::InterpolationRigidConnectorType
        );
        assert!(
            interpolation
                .set_sub_type(RigidConnectorTypes::RigidRigidConnectorType)
                .is_ok()
        );
        assert_eq!(
            interpolation.sub_type(),
            RigidConnectorTypes::RigidRigidConnectorType
        );
    }

    #[test]
    fn rigid_masks_have_no_at_least_one_rule() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // An all-false mask is legal (U-13 a) and reads back all-false.
        assert!(
            connector
                .set_fixed_translations(Some(AxisMaskDefinition::create(false, false, false)))
                .is_ok()
        );
        assert_eq!(
            connector.fixed_translations().flags(),
            [false, false, false]
        );
        assert!(
            connector
                .set_fixed_rotations(Some(AxisMaskDefinition::create(false, true, false)))
                .is_ok()
        );
        assert_eq!(connector.fixed_rotations().flags(), [false, true, false]);
        // Null fails with code 3 and keeps the old mask.
        assert_eq!(
            connector.set_fixed_translations(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            connector.fixed_translations().flags(),
            [false, false, false]
        );
        assert_eq!(
            connector.set_fixed_rotations(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    // -- bolt add (§10.4) -------------------------------------------------------------

    #[test]
    fn add_bolt_threaded_hole_succeeds() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();

        let connector = connectors.add(Some(&input), &registry).unwrap();
        assert_eq!(
            connector.connector_type(),
            ConnectorTypes::BoltConnectorType
        );
        assert_eq!(connector.name(), "BoltConnector1");
        assert_eq!(connector.bolt_head_location(), Some(head));
        assert_eq!(connector.nut_or_thread_location(), Some(thread));
        assert_eq!(connector.definition().unwrap().diameter(), 0.5);
        // entities is the head and the nut/thread location.
        assert_eq!(connector.entities(), [head, thread]);
        // The rigid members are empty on a bolt connector.
        assert!(connector.anchor_point().is_empty());
        assert!(
            !connector
                .definition()
                .unwrap()
                .nut_washer_height()
                .has_value()
        );
    }

    #[test]
    fn add_bolt_rejects_shape_mismatches() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (mut registry, head, thread, planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let bad = ErrorCode::BadApiCall;
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();

        // A face is not accepted as the head selection itself.
        let face_head = connectors
            .create_bolt_connector_input(planar, thread, Some(def.clone()))
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&face_head), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // The head edge must be circular: a linear edge sharing the same two
        // faces fails.
        let body = head.body;
        let linear = registry
            .add_edge_with_curve(body, EdgeCurve::Linear)
            .unwrap();
        registry.link_edge_face(linear, planar);
        let linear_head = connectors
            .create_bolt_connector_input(linear, thread, Some(def.clone()))
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&linear_head), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // The head edge must be shared by a planar face and a cylindrical or
        // conical face: a circular edge beside a planar face only fails.
        let lone = registry
            .add_edge_with_curve(body, EdgeCurve::Circular)
            .unwrap();
        registry.link_edge_face(lone, planar);
        let lone_head = connectors
            .create_bolt_connector_input(lone, thread, Some(def.clone()))
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&lone_head), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // ThreadedHole nut: a planar face is a mismatched pair.
        let mismatched = connectors
            .create_bolt_connector_input(head, planar, Some(def))
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&mismatched), &registry)
                .unwrap_err()
                .code(),
            bad
        );

        // A directly built input with null locations or definition fails.
        let empty = ConnectorInput::new(ConnectorTypes::BoltConnectorType, OwnerId(1));
        assert_eq!(
            connectors.add(Some(&empty), &registry).unwrap_err().code(),
            bad
        );
    }

    #[test]
    fn bolt_with_nut_accepts_planar_face_or_head_shaped_edge() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, head, thread, planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def = BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, None, None).unwrap();

        // A planar face is accepted.
        let input = connectors
            .create_bolt_connector_input(head, planar, Some(def.clone()))
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        // The head-shaped circular edge is accepted as the nut location too.
        let input2 = connectors
            .create_bolt_connector_input(head, head, Some(def.clone()))
            .unwrap();
        let second = connectors.add(Some(&input2), &registry).unwrap();
        assert_eq!(second.name(), "BoltConnector2");

        // A cylindrical face is refused for BoltWithNut.
        let bad_nut = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        assert_eq!(
            connectors
                .add(Some(&bad_nut), &registry)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    // -- the U-13 b inference and overlap rules ------------------------------------------

    #[test]
    fn threaded_hole_inference_fails_without_an_engagement_range() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        // No engagement recorded on the thread face.
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(None);
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.0, 0.0, 0.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        let err = connectors.add(Some(&input), &registry).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("engagement"));
    }

    #[test]
    fn threaded_hole_usable_length_exceeding_inferred_length_rejected() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        // Engagement (0, 3): the inferred length is the far end, 3.
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 3.0)));
        // usable 5 given, length 0 inferred = 3 < 5.
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 0.0, 5.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        let err = connectors.add(Some(&input), &registry).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("usable thread length"));
    }

    #[test]
    fn threaded_hole_thread_outside_hole_range_rejected() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        // Engagement (5, 8): the thread [0, 2] does not overlap it.
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((5.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 2.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        let err = connectors.add(Some(&input), &registry).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("overlap"));

        // A thread [0, 6] overlaps [5, 8] and is accepted.
        let mut connectors2 = Connectors::new(OwnerId(1), MODEL);
        let (registry2, head2, thread2, _p, _s) = bolt_fixture(Some((5.0, 8.0)));
        let def2 =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 6.0, None).unwrap();
        let input2 = connectors2
            .create_bolt_connector_input(head2, thread2, Some(def2))
            .unwrap();
        assert!(connectors2.add(Some(&input2), &registry2).is_ok());
    }

    #[test]
    fn threaded_hole_inferred_pair_is_accepted() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        // Both lengths 0 (infer): the fixture infers (8, 8) for a (0, 8)
        // range — 8 <= 8 and the thread overlaps the range.
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.0, 0.0, 0.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        assert!(connectors.add(Some(&input), &registry).is_ok());
    }

    // -- bolt members (§10.4) -----------------------------------------------------------

    #[test]
    fn bolt_definition_set_rules() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        // Engagement (5, 8): the initial definition (usable 6) overlaps.
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((5.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 6.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def.clone()))
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // A different subtype returns false and keeps the definition.
        let nut_def =
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, None, None).unwrap();
        assert!(!connector.set_definition(&nut_def, &registry).unwrap());
        assert_eq!(connector.definition().unwrap().sub_type(), def.sub_type());

        // A matching subtype whose thread does not overlap fails with code 3.
        let bad =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 2.0, None).unwrap();
        assert_eq!(
            connector
                .set_definition(&bad, &registry)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );

        // A matching, valid definition is stored.
        let good =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.25, 12.0, 7.0, None).unwrap();
        assert!(connector.set_definition(&good, &registry).is_ok());
        assert_eq!(connector.definition().unwrap().diameter(), 0.25);
        assert_eq!(
            connector.definition().unwrap().length().value().unwrap(),
            12.0
        );
    }

    #[test]
    fn bolt_preload_get_set() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // The default is axial with value 0.
        let preload = connector.preload().unwrap();
        assert_eq!(
            preload.preload_type(),
            BoltPreloadTypes::AxialBoltPreloadType
        );
        assert_eq!(preload.preload_value(), 0.0);

        // A torque preload replaces it as a snapshot.
        let torque = PreloadDefinition::create_torque_preload(250.0, 0.2).unwrap();
        assert!(connector.set_preload(&torque).is_ok());
        assert_eq!(
            connector.preload().unwrap().preload_type(),
            BoltPreloadTypes::TorqueBoltPreloadType
        );
        assert_eq!(connector.preload().unwrap().preload_value(), 250.0);
        assert_eq!(connector.preload().unwrap().torque_coefficient(), 0.2);
    }

    #[test]
    fn bolt_material_tracking() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        let input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // Default: nothing assigned, not overridden.
        assert!(!connector.is_material_overridden());
        assert_eq!(connector.material(), None);
        assert_eq!(connector.elastic_modulus(), None);
        assert_eq!(connector.poissons_ratio(), None);
        assert_eq!(connector.thermal_expansion_coefficient(), None);
        assert_eq!(connector.density(), None);

        // A named material: not overridden; the port resolves a name to itself.
        assert!(connector.assign_material("Steel").unwrap());
        assert!(!connector.is_material_overridden());
        assert_eq!(connector.material().as_deref(), Some("Steel"));

        // An empty name returns false and keeps the state.
        assert!(!connector.assign_material("").unwrap());
        assert_eq!(connector.material().as_deref(), Some("Steel"));

        // A custom material overrides; the elastic getters report it.
        assert!(
            connector
                .assign_custom_material(2000.0, 0.3, 1.2e-5, 0.008)
                .unwrap()
        );
        assert!(connector.is_material_overridden());
        assert_eq!(connector.material(), None);
        assert_eq!(connector.elastic_modulus(), Some(2000.0));
        assert_eq!(connector.poissons_ratio(), Some(0.3));
        assert_eq!(connector.thermal_expansion_coefficient(), Some(1.2e-5));
        assert_eq!(connector.density(), Some(0.008));

        // A non-positive or NaN value returns false and keeps the override.
        assert!(
            !connector
                .assign_custom_material(-1.0, 0.3, 1.2e-5, 0.008)
                .unwrap()
        );
        assert_eq!(connector.elastic_modulus(), Some(2000.0));
        assert!(
            !connector
                .assign_custom_material(f64::NAN, 0.3, 1.2e-5, 0.008)
                .unwrap()
        );
        assert_eq!(connector.elastic_modulus(), Some(2000.0));

        // assignMaterial works in either state and clears the override.
        assert!(connector.assign_material("Aluminum").unwrap());
        assert!(!connector.is_material_overridden());
        assert_eq!(connector.material().as_deref(), Some("Aluminum"));
        assert_eq!(connector.elastic_modulus(), None);
    }

    #[test]
    fn bolt_input_material_copies_to_connector() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        let mut input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();

        // The input accepts the custom material; an invalid one returns false
        // and keeps the state.
        assert!(input.assign_custom_material(1500.0, 0.35, 2.0e-5, 0.004));
        assert!(!input.assign_custom_material(0.0, 0.35, 2.0e-5, 0.004));
        assert!(input.is_material_overridden());

        let connector = connectors.add(Some(&input), &registry).unwrap();
        assert!(connector.is_material_overridden());
        assert_eq!(connector.elastic_modulus(), Some(1500.0));
        assert_eq!(connector.density(), Some(0.004));
    }

    #[test]
    fn redefine_replaces_geometry_and_definition_but_keeps_state() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (mut registry, head, thread, _planar, _shaft) = bolt_fixture(Some((0.0, 8.0)));
        let def =
            BoltConnectorDefinition::create_threaded_hole_subtype(0.5, 10.0, 8.0, None).unwrap();
        let mut input = connectors
            .create_bolt_connector_input(head, thread, Some(def))
            .unwrap();
        input.assign_material("Steel");
        input.set_preload(&PreloadDefinition::create_torque_preload(250.0, 0.2).unwrap());
        connectors.add(Some(&input), &registry).unwrap();

        // A second valid bolt geometry on a second body, plus a
        // BoltWithNut definition with a different subtype.
        let body2 = registry.add_body_in_model(MODEL);
        let head2 = registry
            .add_edge_with_curve(body2, EdgeCurve::Circular)
            .unwrap();
        let planar2 = registry
            .add_face_with_surface(body2, FaceSurface::Planar)
            .unwrap();
        let shaft2 = registry
            .add_face_with_surface(body2, FaceSurface::Cylindrical)
            .unwrap();
        registry.link_edge_face(head2, planar2);
        registry.link_edge_face(head2, shaft2);
        let thread2 = registry
            .add_face_with_surface(body2, FaceSurface::Cylindrical)
            .unwrap();
        registry.set_thread_engagement(thread2, 0.0, 6.0);
        let def2 =
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.25, None, Some(0.3)).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // The redefine changes the subtype — the only way to do so.
        assert!(
            connector
                .redefine(head2, planar2, &def2, &registry)
                .unwrap()
        );
        assert_eq!(
            connector.definition().unwrap().sub_type(),
            BoltConnectorSubTypes::BoltWithNutSubType
        );
        assert_eq!(connector.bolt_head_location(), Some(head2));
        assert_eq!(connector.nut_or_thread_location(), Some(planar2));
        assert_eq!(connector.entities(), [head2, planar2]);
        // The preload and the material choice are kept.
        assert_eq!(connector.preload().unwrap().preload_value(), 250.0);
        assert_eq!(connector.material().as_deref(), Some("Steel"));
        assert!(!connector.is_material_overridden());

        // A mismatched nut/thread shape returns false and keeps the geometry.
        assert!(
            !connector
                .redefine(head2, thread2, &def2, &registry)
                .unwrap()
        );
        assert_eq!(connector.bolt_head_location(), Some(head2));
        assert_eq!(connector.nut_or_thread_location(), Some(planar2));

        // Only a bolt connector can be redefined.
        let rigid = Connector {
            kind: ConnectorTypes::RigidBodyConnectorType,
            name: String::from("R"),
            suppressed: false,
            visible: true,
            deleted: false,
            entities: vec![],
            anchor_points: vec![],
            dependent_entities: vec![],
            rigid_sub_type: RigidConnectorTypes::RigidRigidConnectorType,
            fixed_translations: AxisMaskDefinition::create(true, true, true),
            fixed_rotations: AxisMaskDefinition::create(true, true, true),
            bolt_head_location: None,
            nut_or_thread_location: None,
            definition: None,
            preload: None,
            material_name: None,
            custom_material: None,
            material_overridden: false,
        };
        let mut rigid = rigid;
        assert_eq!(
            rigid
                .redefine(head2, planar2, &def2, &registry)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    // -- base members (§10.2) --------------------------------------------------------------

    #[test]
    fn connector_name_suppression_visibility_rules() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        let connector = &mut connectors.items_mut()[0];
        // An empty name fails with code 3; a rename reads back verbatim.
        assert_eq!(
            connector.set_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(connector.set_name("Clamp A").is_ok());
        assert_eq!(connector.name(), "Clamp A");
        // Suppression and visibility.
        assert!(connector.set_suppressed(true).is_ok());
        assert!(connector.is_suppressed());
        assert!(connector.set_visible(false).is_ok());
        assert!(!connector.is_visible());
    }

    #[test]
    fn connector_health_follows_suppression_and_references() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (mut registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        // Live references: not excluded.
        assert_ne!(
            connectors.item(0).unwrap().health_status(&registry),
            HealthStatuses::ExcludedHealthStatus
        );
        // Suppressed: Excluded.
        connectors.items_mut()[0].set_suppressed(true).unwrap();
        assert_eq!(
            connectors.item(0).unwrap().health_status(&registry),
            HealthStatuses::ExcludedHealthStatus
        );
        // Deleting the body loses every reference: Invalid.
        connectors.items_mut()[0].set_suppressed(false).unwrap();
        let body = registry.bodies().next().unwrap();
        registry.remove_body(body);
        assert_eq!(
            connectors.item(0).unwrap().health_status(&registry),
            HealthStatuses::InvalidHealthStatus
        );
    }

    #[test]
    fn delete_me_rules() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        assert!(connectors.items_mut()[0].delete_me().unwrap());
        // A deleted connector is no longer found.
        assert_eq!(connectors.count(), 0);
        assert!(connectors.item(0).is_err());
        assert!(
            connectors
                .item_by_name("RigidBodyConnector1")
                .unwrap()
                .is_none()
        );

        // A second delete and every setter fail with code 4.
        let deleted = &mut connectors.items_mut()[0];
        assert_eq!(
            deleted.delete_me().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.set_name("X").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.set_suppressed(true).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    #[test]
    fn item_and_item_by_name_rules() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        // item raises when the index is out of range.
        assert_eq!(
            connectors.item(1).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // itemByName: an empty name fails; no match returns null without an
        // error; the match is case-sensitive.
        assert_eq!(
            connectors.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(
            connectors
                .item_by_name("RigidBodyConnector2")
                .unwrap()
                .is_none()
        );
        assert!(
            connectors
                .item_by_name("rigidbodyconnector1")
                .unwrap()
                .is_none()
        );
        assert!(
            connectors
                .item_by_name("RigidBodyConnector1")
                .unwrap()
                .is_some()
        );
    }

    #[test]
    fn deleted_collection_fails_code_4() {
        let mut connectors = Connectors::new(OwnerId(1), MODEL);
        let (registry, _body, anchors, dependents) = rigid_fixture();
        let input = connectors
            .create_rigid_body_connector_input(anchors, dependents)
            .unwrap();
        connectors.add(Some(&input), &registry).unwrap();

        connectors.set_deleted();
        assert_eq!(
            connectors.item(0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            connectors
                .item_by_name("RigidBodyConnector1")
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            connectors.add(Some(&input), &registry).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }
}
