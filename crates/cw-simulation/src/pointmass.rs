//! Point masses (§11): the per-study [`PointMasses`] collection of automatic
//! and manual point masses, their input factories, and the object rules.
//!
//! The study owns the collection (it is null on study types that do not support
//! point masses, §5.1/§11.1 — the study module enforces that); automatic point
//! masses are additionally refused on modal and generative studies, which
//! [`PointMasses`] enforces itself from the study type it is built with.
//!
//! # Port fixtures (the spec does not settle these; they are reported with the
//! build, not kept in the crate)
//!
//! * Default names are the kind word plus the collection's running number for
//!   that kind (`AutomaticPointMass1`, `ManualPointMass2`, ...), the same
//!   convention as the load and connector names.
//! * Design-backed source solids contribute their integrated mass and first
//!   moment. A bare selection registry can only supply an explicit mass.
//! * Components do not exist in the port registry; the automatic source list
//!   accepts bodies only (a `Component` would be the other accepted source).
//! * The collection's browser visibility defaults to visible (no default is
//!   documented).
//! * `createAutomaticPointMassInput` "always null on Generative Design" has no
//!   reachable path: a generative study cannot be created through the in-scope
//!   API (§5.1 refuses it), and the collection never learns of one.
//! * Setting an unknown `positionType` value is stored (only the Reference rule
//!   is documented); the object-level `reference` setter rejects anything but a
//!   face, edge or vertex with code 3, mirroring the `add` rule.

use std::collections::BTreeMap;

use cw_math::{Point3, Vector3};

use crate::constraints::OwnerId;
use crate::enums::{HealthStatuses, LoadTypes, PointMassPositionTypes, PointMassTypes, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::loadcase::LoadCases;
use crate::reference::{EntityKind, EntityRef, EntityRegistry, object_health};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// The mass rule of §11: finite and greater than zero, everywhere.
fn valid_mass(mass: f64) -> bool {
    mass.is_finite() && mass > 0.0
}

/// Whether a `Vector3` has all components finite (the offset rule).
fn finite_vector(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

// -- PointMassInput (§11.2) -----------------------------------------------------

/// A point mass input: the automatic and manual inputs in one struct with a
/// [`PointMassTypes`] discriminator (the port models the input classes as one
/// type, the same convention as [`crate::loads::LoadInput`]).
///
/// The base `PointMassInput` has the single member `type`; every other member
/// is get/set. None of the setters validates its argument: the checks are
/// deferred to [`PointMasses::add`] (§11.1).
#[derive(Debug, Clone, PartialEq)]
pub struct PointMassInput {
    kind: PointMassTypes,
    /// The identity stamp: an input created for a different study fails with
    /// code 3 at `add` (§11).
    owner: OwnerId,
    // Automatic members.
    /// The source bodies (or components); at least one is required.
    bodies: Vec<EntityRef>,
    /// `isMassOverridden`: when true, `mass` must also be set.
    is_mass_overridden: bool,
    /// `hideSourceBodies`.
    hide_source_bodies: bool,
    // Shared members.
    /// One or more faces, edges or vertices; the factory requires the list to
    /// be non-empty.
    entities: Vec<EntityRef>,
    /// The mass (kg); `has_mass` records whether it was ever set (a manual
    /// input without a mass fails at `add`).
    mass: f64,
    has_mass: bool,
    // Manual members.
    /// Defaults to `AbsolutePointMassPositionType`.
    position_type: PointMassPositionTypes,
    /// Used when the position type is Reference; a face, edge or vertex.
    reference: Option<EntityRef>,
    /// Measured from the world origin for Absolute and from the reference for
    /// Reference; defaults to (0, 0, 0).
    offset: Vector3,
}

fn properties(bodies: &[EntityRef], registry: &EntityRegistry) -> (f64, Vector3) {
    let mut seen = std::collections::BTreeSet::new();
    let mut mass = 0.;
    let mut moment = Vector3::ZERO;
    for source in bodies {
        if !seen.insert(source.body) {
            continue;
        }
        let (Some(geometry), Some(material)) = (
            registry.geometry(source.body),
            registry.design_material(source.body),
        ) else {
            return (0., Vector3::ZERO);
        };
        let Ok(props) = geometry.brep.mass_properties(1e-6) else {
            return (0., Vector3::ZERO);
        };
        let kg = props.volume * material.density();
        if !valid_mass(kg) {
            return (0., Vector3::ZERO);
        }
        mass += kg;
        moment = moment + (props.centroid - Point3::ORIGIN) * kg;
    }
    if valid_mass(mass) {
        (mass, moment * (1. / mass))
    } else {
        (0., Vector3::ZERO)
    }
}

impl PointMassInput {
    /// Update the inferred mass after selecting a different set of sources.
    pub fn measure(&mut self, registry: &EntityRegistry) {
        if self.kind == PointMassTypes::AutomaticPointMassType && !self.is_mass_overridden {
            self.mass = properties(&self.bodies, registry).0;
            self.has_mass = valid_mass(self.mass);
        }
    }

    /// An input of the given kind stamped with `owner`; the [`PointMasses`]
    /// factories fill in the per-kind properties. The position type defaults
    /// to Absolute and the offset to the zero vector.
    #[must_use]
    pub const fn new(kind: PointMassTypes, owner: OwnerId) -> Self {
        Self {
            kind,
            owner,
            bodies: Vec::new(),
            is_mass_overridden: false,
            hide_source_bodies: false,
            entities: Vec::new(),
            mass: 0.0,
            has_mass: false,
            position_type: PointMassPositionTypes::AbsolutePointMassPositionType,
            reference: None,
            offset: Vector3::ZERO,
        }
    }

    /// `type`: the input's point mass kind ([`PointMassInput`]'s only
    /// documented member).
    #[must_use]
    pub const fn point_mass_type(&self) -> PointMassTypes {
        self.kind
    }

    /// `bodies` (automatic): the source bodies; at least one is required and
    /// validated at `add`.
    #[must_use]
    pub fn bodies(&self) -> &[EntityRef] {
        &self.bodies
    }

    /// `bodies` set.
    pub fn set_bodies(&mut self, bodies: Vec<EntityRef>) {
        self.bodies = bodies;
    }

    /// `entities` (both kinds): one or more faces, edges or vertices;
    /// validated at `add`.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set.
    pub fn set_entities(&mut self, entities: Vec<EntityRef>) {
        self.entities = entities;
    }

    /// `mass` (kg): whether a mass was set at all; a manual input without one
    /// fails at `add`.
    #[must_use]
    pub const fn has_mass(&self) -> bool {
        self.has_mass
    }

    /// `mass` (kg) get.
    #[must_use]
    pub const fn mass(&self) -> f64 {
        self.mass
    }

    /// `mass` set: on an automatic input this also sets
    /// [`is_mass_overridden`](Self::is_mass_overridden) to true (§11.2); no
    /// validation at input time (the value must be finite and > 0 at `add`).
    pub fn set_mass(&mut self, mass: f64) {
        self.mass = mass;
        self.has_mass = true;
        if self.kind == PointMassTypes::AutomaticPointMassType {
            self.is_mass_overridden = true;
        }
    }

    /// `isMassOverridden` (automatic): when true, `mass` must also be set;
    /// validated at `add`.
    #[must_use]
    pub const fn is_mass_overridden(&self) -> bool {
        self.is_mass_overridden
    }

    /// `isMassOverridden` set.
    pub const fn set_is_mass_overridden(&mut self, overridden: bool) {
        self.is_mass_overridden = overridden;
    }

    /// `hideSourceBodies` (automatic).
    #[must_use]
    pub const fn hide_source_bodies(&self) -> bool {
        self.hide_source_bodies
    }

    /// `hideSourceBodies` set.
    pub const fn set_hide_source_bodies(&mut self, hide: bool) {
        self.hide_source_bodies = hide;
    }

    /// `positionType` (manual): defaults to `AbsolutePointMassPositionType`.
    #[must_use]
    pub const fn position_type(&self) -> PointMassPositionTypes {
        self.position_type
    }

    /// `positionType` set; no validation at input time (Reference without a
    /// reference fails at `add`).
    pub const fn set_position_type(&mut self, position_type: PointMassPositionTypes) {
        self.position_type = position_type;
    }

    /// `reference` (manual): used when the position type is Reference; a new
    /// manual point mass reads null.
    #[must_use]
    pub const fn reference(&self) -> Option<EntityRef> {
        self.reference
    }

    /// `reference` set.
    pub const fn set_reference(&mut self, reference: Option<EntityRef>) {
        self.reference = reference;
    }

    /// `offset` (`Vector3D`, cm): measured from the world origin for Absolute
    /// and from the reference for Reference; defaults to (0, 0, 0).
    #[must_use]
    pub const fn offset(&self) -> Vector3 {
        self.offset
    }

    /// `offset` set; non-finite components fail at `add` (the spec's "rejects
    /// null" has no path: `Vector3` is a value).
    pub const fn set_offset(&mut self, offset: Vector3) {
        self.offset = offset;
    }
}

// -- PointMass (§11.3) -------------------------------------------------------------

/// A point mass: automatic or manual, discriminated by
/// [`PointMass::point_mass_type`] (the port models the `PointMass` base and
/// its two subclasses as one type).
///
/// The automatic members are inert on a manual point mass and the manual
/// members inert on an automatic one.
#[derive(Debug, Clone)]
pub struct PointMass {
    pub(crate) kind: PointMassTypes,
    pub(crate) name: String,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
    /// The entity set: for a manual point mass the validated faces, edges and
    /// vertices; for an automatic one the union of the source bodies and the
    /// entity list (the base rule "whole bodies are rejected" does not
    /// restrict automatic point masses, §11.3).
    pub(crate) entities: Vec<EntityRef>,
    // Automatic members.
    /// The source bodies or components.
    pub(crate) bodies: Vec<EntityRef>,
    /// The mass (kg): the explicit value when overridden, otherwise the
    /// auto-calculated mass.
    pub(crate) mass: f64,
    /// Derived from the attached design and rebuilt on document attachment.
    pub(crate) computed: (f64, Vector3),
    pub(crate) is_mass_overridden: bool,
    pub(crate) hide_source_bodies: bool,
    // Manual members.
    pub(crate) position_type: PointMassPositionTypes,
    pub(crate) reference: Option<EntityRef>,
    pub(crate) offset: Vector3,
}

impl PointMass {
    /// `type`: `AutomaticPointMassType` or `ManualPointMassType`.
    #[must_use]
    pub const fn point_mass_type(&self) -> PointMassTypes {
        self.kind
    }

    /// `name`: **fails with code 4 on a stale handle** after [`delete_me`]
    /// (§11); renames read back verbatim.
    pub fn name(&self) -> Result<&str, SimError> {
        self.not_deleted()?;
        Ok(&self.name)
    }

    /// `name` set: an empty name fails with code 3 (the shared name rule of
    /// §1.2); a deleted point mass fails with code 4.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the point mass name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `isSuppressed`: a suppressed point mass is left out of solving and
    /// reports `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; no point mass kind is documented as unsupported for
    /// suppression, so the port returns true.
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

    /// `isVisible` set; a deleted point mass fails with code 4.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// `entities` (§11.3): the entity set — for a manual point mass the
    /// faces, edges and vertices it was created with (whole bodies are
    /// rejected); for an automatic one the union of the source bodies and the
    /// entity list.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `mass` (kg): **fails with code 4 on a stale handle** after
    /// [`delete_me`] (§11).
    pub fn mass(&self) -> Result<f64, SimError> {
        self.not_deleted()?;
        Ok(self.mass)
    }

    /// `mass` set: the value must be finite and greater than zero (0, -1,
    /// NaN and +inf fail with code 3); setting it on an automatic point mass
    /// also makes [`is_mass_overridden`](Self::is_mass_overridden) true
    /// (§11.3).
    pub fn set_mass(&mut self, mass: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !valid_mass(mass) {
            return Err(bad_api("the mass must be finite and greater than zero"));
        }
        self.mass = mass;
        if self.kind == PointMassTypes::AutomaticPointMassType {
            self.is_mass_overridden = true;
        }
        Ok(true)
    }

    /// `healthStatus`: recomputed on every query, not only while the
    /// workspace is active (§11.3) — suppressed reports `ExcludedHealthStatus`,
    /// otherwise the re-resolution of the entity set.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> HealthStatuses {
        object_health(&self.entities, registry, self.suppressed)
    }

    /// Whether the API object is still alive (§11: any call on a deleted
    /// object fails with code 4).
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    /// `deleteMe()`: after deletion, `mass`, `name` and `deleteMe` on the
    /// stale handle fail with code 4 (§11).
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.deleted = true;
        Ok(true)
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the point mass has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- automatic members (§11.3) ---------------------------------------------

    /// `bodies` (automatic): the source bodies or components.
    #[must_use]
    pub fn bodies(&self) -> &[EntityRef] {
        &self.bodies
    }

    /// `bodies` set; no validation beyond the deleted object is documented
    /// (the source-kind and ownership rules are `add` rules).
    pub fn set_bodies(&mut self, bodies: Vec<EntityRef>) -> Result<bool, SimError> {
        self.not_deleted()?;
        let attachments = self.attachments().to_vec();
        self.entities = bodies.clone();
        self.entities.extend(attachments);
        self.bodies = bodies;
        self.computed = (0., Vector3::ZERO);
        Ok(true)
    }

    /// Center of gravity of the source solids in model coordinates (cm).
    #[must_use]
    pub const fn location(&self) -> Vector3 {
        self.computed.1
    }

    /// Geometry receiving the mass, excluding its source solids.
    #[must_use]
    pub fn attachments(&self) -> &[EntityRef] {
        self.entities
            .strip_prefix(self.bodies.as_slice())
            .unwrap_or(&self.entities)
    }

    /// Rebuild derived values when design geometry or material changes.
    pub fn refresh(&mut self, registry: &EntityRegistry) {
        if self.kind == PointMassTypes::AutomaticPointMassType && !self.deleted {
            self.computed = properties(&self.bodies, registry);
            if !self.is_mass_overridden {
                self.mass = self.computed.0;
            }
        }
    }

    /// `isMassOverridden` (automatic): when true, `mass` must also be set;
    /// validated at `add`.
    #[must_use]
    pub const fn is_mass_overridden(&self) -> bool {
        self.is_mass_overridden
    }

    /// `isMassOverridden` set.
    pub const fn set_is_mass_overridden(&mut self, overridden: bool) {
        self.is_mass_overridden = overridden;
    }

    /// `hideSourceBodies` (automatic).
    #[must_use]
    pub const fn hide_source_bodies(&self) -> bool {
        self.hide_source_bodies
    }

    /// `hideSourceBodies` set.
    pub const fn set_hide_source_bodies(&mut self, hide: bool) {
        self.hide_source_bodies = hide;
    }

    /// `positionType` (manual): defaults to `AbsolutePointMassPositionType`.
    #[must_use]
    pub const fn position_type(&self) -> PointMassPositionTypes {
        self.position_type
    }

    /// `positionType` set; no validation at input time (Reference without a
    /// reference fails at `add`).
    pub const fn set_position_type(&mut self, position_type: PointMassPositionTypes) {
        self.position_type = position_type;
    }

    /// `reference` (manual): used when the position type is Reference; a new
    /// manual point mass reads null.
    #[must_use]
    pub const fn reference(&self) -> Option<EntityRef> {
        self.reference
    }

    /// `reference` set.
    pub const fn set_reference(&mut self, reference: Option<EntityRef>) {
        self.reference = reference;
    }

    /// `offset` (`Vector3D`, cm): measured from the world origin for Absolute
    /// and from the reference for Reference; defaults to (0, 0, 0).
    #[must_use]
    pub const fn offset(&self) -> Vector3 {
        self.offset
    }

    /// `offset` set; non-finite components fail at `add` (the spec's "rejects
    /// null" has no path: `Vector3` is a value).
    pub const fn set_offset(&mut self, offset: Vector3) {
        self.offset = offset;
    }
}

// -- PointMass (§11.3) -------------------------------------------------------------

/// A point mass: automatic or manual, discriminated by
/// [`PointMass::point_mass_type`] (the port models the `PointMass` base and
/// its two subclasses as one type).
///
/// The automatic members are inert on a manual point mass and the manual
/// members inert on an automatic one.
#[derive(Debug, Clone)]
pub struct PointMass {
    pub(crate) kind: PointMassTypes,
    pub(crate) name: String,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
    /// The entity set: for a manual point mass the validated faces, edges and
    /// vertices; for an automatic one the union of the source bodies and the
    /// entity list (the base rule "whole bodies are rejected" does not
    /// restrict automatic point masses, §11.3).
    pub(crate) entities: Vec<EntityRef>,
    // Automatic members.
    /// The source bodies or components.
    pub(crate) bodies: Vec<EntityRef>,
    /// The mass (kg): the explicit value when overridden, otherwise the
    /// auto-calculated mass.
    pub(crate) mass: f64,
    /// Derived from the attached design and rebuilt on document attachment.
    pub(crate) computed: (f64, Vector3),
    pub(crate) is_mass_overridden: bool,
    pub(crate) hide_source_bodies: bool,
    // Manual members.
    pub(crate) position_type: PointMassPositionTypes,
    pub(crate) reference: Option<EntityRef>,
    pub(crate) offset: Vector3,
}

impl PointMass {
    /// `type`: `AutomaticPointMassType` or `ManualPointMassType`.
    #[must_use]
    pub const fn point_mass_type(&self) -> PointMassTypes {
        self.kind
    }

    /// `name`: **fails with code 4 on a stale handle** after [`delete_me`]
    /// (§11); renames read back verbatim.
    pub fn name(&self) -> Result<&str, SimError> {
        self.not_deleted()?;
        Ok(&self.name)
    }

    /// `name` set: an empty name fails with code 3 (the shared name rule of
    /// §1.2); a deleted point mass fails with code 4.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the point mass name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `isSuppressed`: a suppressed point mass is left out of solving and
    /// reports `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; no point mass kind is documented as unsupported for
    /// suppression, so the port returns true.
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

    /// `isVisible` set; a deleted point mass fails with code 4.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// `entities` (§11.3): the entity set — for a manual point mass the
    /// faces, edges and vertices it was created with (whole bodies are
    /// rejected); for an automatic one the union of the source bodies and the
    /// entity list.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `mass` (kg): **fails with code 4 on a stale handle** after
    /// [`delete_me`] (§11).
    pub fn mass(&self) -> Result<f64, SimError> {
        self.not_deleted()?;
        Ok(self.mass)
    }

    /// `mass` set: the value must be finite and greater than zero (0, -1,
    /// NaN and +inf fail with code 3); setting it on an automatic point mass
    /// also makes [`is_mass_overridden`](Self::is_mass_overridden) true
    /// (§11.3).
    pub fn set_mass(&mut self, mass: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !valid_mass(mass) {
            return Err(bad_api("the mass must be finite and greater than zero"));
        }
        self.mass = mass;
        if self.kind == PointMassTypes::AutomaticPointMassType {
            self.is_mass_overridden = true;
        }
        Ok(true)
    }

    /// `healthStatus`: recomputed on every query, not only while the
    /// workspace is active (§11.3) — suppressed reports `ExcludedHealthStatus`,
    /// otherwise the re-resolution of the entity set.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> HealthStatuses {
        object_health(&self.entities, registry, self.suppressed)
    }

    /// Whether the API object is still alive (§11: any call on a deleted
    /// object fails with code 4).
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    /// `deleteMe()`: after deletion, `mass`, `name` and `deleteMe` on the
    /// stale handle fail with code 4 (§11).
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.deleted = true;
        Ok(true)
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the point mass has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- automatic members (§11.3) ---------------------------------------------

    /// `bodies` (automatic): the source bodies or components.
    #[must_use]
    pub fn bodies(&self) -> &[EntityRef] {
        &self.bodies
    }

    /// `bodies` set; no validation beyond the deleted object is documented
    /// (the source-kind and ownership rules are `add` rules).
    pub fn set_bodies(&mut self, bodies: Vec<EntityRef>) -> Result<bool, SimError> {
        self.not_deleted()?;
        let attachments = self.attachments().to_vec();
        self.entities = bodies.clone();
        self.entities.extend(attachments);
        self.bodies = bodies;
        self.computed = (0., Vector3::ZERO);
        Ok(true)
    }

    /// `location` (automatic, `Point3D` cm): the combined center of gravity
    /// derived from the bodies. The port registry carries no geometry, so the
    /// location is the zero vector (documented port fixture).
    #[must_use]
    pub const fn location(&self) -> Vector3 {
        Vector3::ZERO
    }

    /// `isMassOverridden` (automatic): true once an explicit mass is set;
    /// false on a new automatic point mass.
    #[must_use]
    pub const fn is_mass_overridden(&self) -> bool {
        self.is_mass_overridden
    }

    /// `isMassOverridden` set: setting true needs a positive finite mass
    /// (otherwise returns false); setting false restores the auto-calculated
    /// mass and clears the override.
    pub fn set_is_mass_overridden(&mut self, overridden: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        if overridden {
            if !valid_mass(self.mass) {
                return Ok(false);
            }
            self.is_mass_overridden = true;
            return Ok(true);
        }
        // Restoring the auto-calculated mass.
        self.mass = self.computed.0;
        self.is_mass_overridden = false;
        Ok(true)
    }

    /// `hideSourceBodies` (automatic): false on a new automatic point mass.
    #[must_use]
    pub const fn hide_source_bodies(&self) -> bool {
        self.hide_source_bodies
    }

    /// `hideSourceBodies` set.
    pub fn set_hide_source_bodies(&mut self, hide: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.hide_source_bodies = hide;
        Ok(true)
    }

    // -- manual members (§11.3) --------------------------------------------------

    /// `positionType` (manual): defaults to `AbsolutePointMassPositionType`;
    /// a new manual point mass reads it.
    #[must_use]
    pub const fn position_type(&self) -> PointMassPositionTypes {
        self.position_type
    }

    /// `positionType` set: setting
    /// [`ReferencePointMassPositionType`](PointMassPositionTypes::ReferencePointMassPositionType)
    /// needs a valid reference to be set first, otherwise returns false. An
    /// undocumented value (such as Unknown) is stored (port fixture).
    pub fn set_position_type(
        &mut self,
        position_type: PointMassPositionTypes,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if position_type == PointMassPositionTypes::ReferencePointMassPositionType
            && self.reference.is_none()
        {
            return Ok(false);
        }
        self.position_type = position_type;
        Ok(true)
    }

    /// `reference` (manual): a face, edge or vertex used when the position
    /// type is Reference; a new manual point mass reads null.
    #[must_use]
    pub const fn reference(&self) -> Option<EntityRef> {
        self.reference
    }

    /// `reference` set: setting null clears it, switches the position type to
    /// Absolute and **keeps the current offset numbers** (§11.3). A reference
    /// that is not a face, edge or vertex fails with code 3 (the `add` rule
    /// "a body as reference fails" reads the same at the setter).
    pub fn set_reference(&mut self, reference: Option<EntityRef>) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(r) = reference else {
            self.reference = None;
            self.position_type = PointMassPositionTypes::AbsolutePointMassPositionType;
            return Ok(true);
        };
        if !matches!(
            r.kind,
            EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
        ) {
            return Err(bad_api(
                "the point mass reference must be a face, edge or vertex",
            ));
        }
        self.reference = Some(r);
        Ok(true)
    }

    /// `offset` (`Vector3D`, cm).
    #[must_use]
    pub const fn offset(&self) -> Vector3 {
        self.offset
    }

    /// `offset` set: non-finite components fail with code 3 (the spec's
    /// "rejects null" has no path: `Vector3` is a value).
    pub fn set_offset(&mut self, offset: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !finite_vector(offset) {
            return Err(bad_api("the offset components must be finite"));
        }
        self.offset = offset;
        Ok(true)
    }
}

// -- PointMasses (§11.1) -------------------------------------------------------------

/// The English class word of a point mass kind, used for the port's default
/// names (the spec does not fix them; see the module notes) and for error
/// messages.
#[must_use]
pub const fn point_mass_kind_label(kind: PointMassTypes) -> &'static str {
    match kind {
        PointMassTypes::UnknownPointMassType => "PointMass",
        PointMassTypes::AutomaticPointMassType => "AutomaticPointMass",
        PointMassTypes::ManualPointMassType => "ManualPointMass",
    }
}

/// The per-study point mass collection (§11.1): built with the study's model
/// and type; automatic point masses are refused on modal and generative
/// studies from the stored type.
#[derive(Debug, Clone)]
pub struct PointMasses {
    pub(crate) items: Vec<PointMass>,
    pub(crate) owner: OwnerId,
    pub(crate) model: u32,
    pub(crate) study_type: StudyTypes,
    pub(crate) deleted: bool,
    /// The collection's browser visibility; defaults to visible (port
    /// fixture — no default is documented).
    pub(crate) visible: bool,
    pub(crate) name_counters: BTreeMap<u32, u32>,
}

impl PointMasses {
    /// A collection over a study's model and type; `owner` stamps the inputs
    /// the factories create.
    #[must_use]
    pub const fn new(owner: OwnerId, model: u32, study_type: StudyTypes) -> Self {
        Self {
            items: Vec::new(),
            owner,
            model,
            study_type,
            deleted: false,
            visible: true,
            name_counters: BTreeMap::new(),
        }
    }

    /// The live (not deleted) point masses; `count`, `item` and `itemByName`
    /// see only these.
    fn live(&self) -> impl Iterator<Item = &PointMass> {
        self.items.iter().filter(|p| !p.deleted)
    }

    /// `count`: the number of point masses.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().count()
    }

    /// `item(index)`: **raises** (code 3) when the index is out of range.
    pub fn item(&self, index: usize) -> Result<&PointMass, SimError> {
        self.not_deleted()?;
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: case-sensitive, first match; null without an error
    /// when not found; an empty name fails with code 3 (the shared name rule
    /// of §1.2).
    pub fn item_by_name(&self, name: &str) -> Result<Option<&PointMass>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(self.live().find(|p| p.name == name))
    }

    /// `isVisible`: the collection's visibility in the browser.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// `isVisible` set.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// The stored point masses including deleted ones (the persistence view).
    #[must_use]
    pub fn items(&self) -> &[PointMass] {
        &self.items
    }

    /// The stored point masses including deleted ones, mutably (edit access).
    pub fn items_mut(&mut self) -> &mut [PointMass] {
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
                "the point mass collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- the input factories (§11.1) ---------------------------------------------

    /// `createAutomaticPointMassInput(bodies[], entities[])`: needs at least
    /// one body or component and at least one face, edge or vertex; returns
    /// null otherwise. (Always null on Generative Design — an unreachable path
    /// in the port; see the module notes.) The new input reads
    /// `isMassOverridden` false, `hideSourceBodies` false and its computed
    /// mass.
    #[must_use]
    pub fn create_automatic_point_mass_input(
        &self,
        bodies: Vec<EntityRef>,
        entities: Vec<EntityRef>,
    ) -> Option<PointMassInput> {
        if bodies.is_empty() || entities.is_empty() {
            return None;
        }
        let mut input = PointMassInput::new(PointMassTypes::AutomaticPointMassType, self.owner);
        input.bodies = bodies;
        input.entities = entities;
        Some(input)
    }

    /// `createManualPointMassInput(entities[], mass)`: needs at least one
    /// entity and a mass (kg) greater than zero; returns null otherwise. The
    /// new input reads `AbsolutePointMassPositionType`, a null reference and
    /// the zero offset.
    #[must_use]
    pub fn create_manual_point_mass_input(
        &self,
        entities: Vec<EntityRef>,
        mass: f64,
    ) -> Option<PointMassInput> {
        if entities.is_empty() || !valid_mass(mass) {
            return None;
        }
        let mut input = PointMassInput::new(PointMassTypes::ManualPointMassType, self.owner);
        input.entities = entities;
        input.mass = mass;
        input.has_mass = true;
        Some(input)
    }

    // -- add (§11.1) ----------------------------------------------------------------

    /// `add(input)`: returns the new point mass (cast by `type`). Fails with
    /// code 3 when: the input is null; the input belongs to a different
    /// study; the input's class is unknown; the kind is unsupported on the
    /// study type (automatic on modal and generative); or a shape, mass,
    /// position or ownership check fails.
    ///
    /// Side effect (§11.1): if the active load case has a gravity load and it
    /// is suppressed, `add` unsuppresses it.
    pub fn add(
        &mut self,
        input: Option<&PointMassInput>,
        registry: &EntityRegistry,
        load_cases: &mut LoadCases,
    ) -> Result<&PointMass, SimError> {
        self.not_deleted()?;
        let Some(input) = input else {
            return Err(bad_api("the point mass input is null"));
        };
        if input.owner != self.owner {
            return Err(bad_api("the point mass input belongs to a different study"));
        }
        match input.point_mass_type() {
            PointMassTypes::AutomaticPointMassType => {
                self.add_automatic(input, registry, load_cases)
            }
            PointMassTypes::ManualPointMassType => self.add_manual(input, registry, load_cases),
            PointMassTypes::UnknownPointMassType => Err(bad_api(
                "the input's class is unknown; only automatic and manual point masses are supported",
            )),
        }
    }

    /// The entity-list rule shared by both kinds: every entity must resolve in
    /// this study's model.
    fn check_resolution(
        &self,
        entities: &[EntityRef],
        registry: &EntityRegistry,
    ) -> Result<(), SimError> {
        for e in entities {
            if registry.model_of(e.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        Ok(())
    }

    /// The automatic add: the source bodies must be bodies (or components —
    /// the port has none) and non-empty; the entity list must not contain
    /// bodies ("passing a body as an entity fails"); an overridden mass must
    /// be set, finite and greater than zero.
    fn add_automatic(
        &mut self,
        input: &PointMassInput,
        registry: &EntityRegistry,
        load_cases: &mut LoadCases,
    ) -> Result<&PointMass, SimError> {
        if matches!(
            self.study_type,
            StudyTypes::ModalFrequenciesStudyType | StudyTypes::GenerativeStudyType
        ) {
            return Err(bad_api(
                "automatic point masses are not supported on this study type",
            ));
        }
        if input.bodies().is_empty() {
            return Err(bad_api(
                "the automatic point mass requires at least one source body",
            ));
        }
        for b in input.bodies() {
            if b.kind != EntityKind::Body {
                return Err(bad_api(
                    "the automatic point mass sources must be bodies or components",
                ));
            }
        }
        self.check_resolution(input.bodies(), registry)?;
        // The factory requires the entity list to be non-empty (port fixture:
        // add enforces it too).
        if input.entities().is_empty() {
            return Err(bad_api(
                "the automatic point mass requires at least one entity",
            ));
        }
        for e in input.entities() {
            if !matches!(
                e.kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
            ) {
                return Err(bad_api(
                    "passing a body as an automatic point mass entity fails",
                ));
            }
        }
        self.check_resolution(input.entities(), registry)?;
        if input.is_mass_overridden() && (!input.has_mass() || !valid_mass(input.mass())) {
            return Err(bad_api(
                "an overridden mass must be set, finite and greater than zero",
            ));
        }
        let computed = properties(input.bodies(), registry);
        let mass = if input.is_mass_overridden() {
            input.mass()
        } else {
            computed.0
        };
        let mut entities = input.bodies().to_vec();
        entities.extend_from_slice(input.entities());
        let name = self.next_default_name(input.point_mass_type());
        let point_mass = PointMass {
            kind: input.point_mass_type(),
            name,
            suppressed: false,
            visible: true,
            deleted: false,
            entities,
            bodies: input.bodies().to_vec(),
            mass,
            computed,
            is_mass_overridden: input.is_mass_overridden(),
            hide_source_bodies: input.hide_source_bodies(),
            // The position members are inert on an automatic point mass; the
            // neutral defaults keep them readable.
            position_type: PointMassPositionTypes::AbsolutePointMassPositionType,
            reference: None,
            offset: Vector3::ZERO,
        };
        self.items.push(point_mass);
        unsuppress_active_gravity(load_cases);
        Ok(&self.items[self.items.len() - 1])
    }

    /// The manual add: the entities must be faces, edges or vertices of this
    /// study; the mass must be set, finite and greater than zero; the offset
    /// components must be finite; a Reference position type needs a valid
    /// reference (a face, edge or vertex of this study).
    fn add_manual(
        &mut self,
        input: &PointMassInput,
        registry: &EntityRegistry,
        load_cases: &mut LoadCases,
    ) -> Result<&PointMass, SimError> {
        if input.entities().is_empty() {
            return Err(bad_api(
                "the manual point mass requires at least one entity",
            ));
        }
        for e in input.entities() {
            if !matches!(
                e.kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
            ) {
                return Err(bad_api(
                    "the manual point mass entities must be faces, edges or vertices",
                ));
            }
        }
        self.check_resolution(input.entities(), registry)?;
        if !input.has_mass() || !valid_mass(input.mass()) {
            return Err(bad_api("the mass must be finite and greater than zero"));
        }
        if !finite_vector(input.offset()) {
            return Err(bad_api("the offset components must be finite"));
        }
        if input.position_type() == PointMassPositionTypes::ReferencePointMassPositionType {
            let Some(r) = input.reference() else {
                return Err(bad_api(
                    "the position type is Reference but no reference is set",
                ));
            };
            if !matches!(
                r.kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
            ) {
                return Err(bad_api(
                    "a body cannot be the point mass position reference",
                ));
            }
            if registry.model_of(r.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        let name = self.next_default_name(input.point_mass_type());
        let point_mass = PointMass {
            kind: input.point_mass_type(),
            name,
            suppressed: false,
            visible: true,
            deleted: false,
            entities: input.entities().to_vec(),
            bodies: Vec::new(),
            mass: input.mass(),
            computed: (0., Vector3::ZERO),
            is_mass_overridden: false,
            hide_source_bodies: false,
            position_type: input.position_type(),
            reference: input.reference(),
            offset: input.offset(),
        };
        self.items.push(point_mass);
        unsuppress_active_gravity(load_cases);
        Ok(&self.items[self.items.len() - 1])
    }

    /// The next default name of a kind: the kind's class word followed by the
    /// collection's running number for that kind. The spec does not fix
    /// default point mass names; this is the port's documented fixture (see
    /// [`point_mass_kind_label`]).
    fn next_default_name(&mut self, kind: PointMassTypes) -> String {
        let counter = self.name_counters.entry(kind as u32).or_insert(0);
        *counter += 1;
        format!("{}{counter}", point_mass_kind_label(kind))
    }
}

/// The §11.1 side effect: if the active load case has a gravity load and it is
/// suppressed, unsuppress it. A gravity load can never be deleted (§8), so
/// every gravity load in a live load case is addressed directly.
fn unsuppress_active_gravity(load_cases: &mut LoadCases) {
    let active_id = load_cases.active_state().active_id();
    if active_id == 0 {
        return;
    }
    for load_case in load_cases.items_mut() {
        if load_case.id() == active_id && load_case.is_valid() {
            for load in load_case.loads_mut().items_mut() {
                if load.kind() == LoadTypes::GravityLoadType && load.is_suppressed() {
                    let _ = load.set_suppressed(false);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reference::{EdgeCurve, FaceSurface};

    const MODEL: u32 = 0;

    fn owner() -> OwnerId {
        OwnerId(1)
    }

    /// A registry with one body (model 0) carrying a planar face, a circular
    /// edge and a vertex.
    fn fixture() -> (EntityRegistry, EntityRef, EntityRef, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r
            .add_face_with_surface(body, FaceSurface::Planar)
            .expect("face");
        let edge = r
            .add_edge_with_curve(body, EdgeCurve::Circular)
            .expect("edge");
        let vertex = r.add_entity(body, EntityKind::Vertex).expect("vertex");
        (r, EntityRef::body(body), face, edge, vertex)
    }

    /// A `LoadCases` over the fixture model with the default load case
    /// (active, holding the default gravity load).
    fn load_cases() -> LoadCases {
        let mut lcs = LoadCases::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&EntityRegistry::new()).unwrap();
        lcs
    }

    // -- the input factories (§11.1) ---------------------------------------------

    #[test]
    fn automatic_input_factory_rules() {
        let pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (_r, _body, face, _edge, _vertex) = fixture();

        // Null unless at least one body and at least one entity.
        assert!(
            pm.create_automatic_point_mass_input(vec![], vec![face])
                .is_none()
        );
        assert!(
            pm.create_automatic_point_mass_input(vec![_body], vec![])
                .is_none()
        );

        let input = pm
            .create_automatic_point_mass_input(vec![_body], vec![face])
            .unwrap();
        assert_eq!(
            input.point_mass_type(),
            PointMassTypes::AutomaticPointMassType
        );
        assert_eq!(input.bodies(), &[_body]);
        assert_eq!(input.entities(), &[face]);
        // A new automatic input reads isMassOverridden false and
        // hideSourceBodies false.
        assert!(!input.is_mass_overridden());
        assert!(!input.hide_source_bodies());
        assert!(!input.has_mass());
        // Setting the mass on an automatic input also sets the override.
        let mut input2 = input.clone();
        input2.set_mass(3.0);
        assert!(input2.is_mass_overridden());
        assert_eq!(input2.mass(), 3.0);
    }

    #[test]
    fn manual_input_factory_rules() {
        let pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (_r, _body, face, _edge, _vertex) = fixture();

        // Null without an entity or with an invalid mass.
        assert!(pm.create_manual_point_mass_input(vec![], 1.0).is_none());
        assert!(pm.create_manual_point_mass_input(vec![face], 0.0).is_none());
        assert!(
            pm.create_manual_point_mass_input(vec![face], -1.0)
                .is_none()
        );
        assert!(
            pm.create_manual_point_mass_input(vec![face], f64::NAN)
                .is_none()
        );
        assert!(
            pm.create_manual_point_mass_input(vec![face], f64::INFINITY)
                .is_none()
        );

        let input = pm.create_manual_point_mass_input(vec![face], 2.5).unwrap();
        assert_eq!(input.point_mass_type(), PointMassTypes::ManualPointMassType);
        assert_eq!(input.entities(), &[face]);
        assert_eq!(input.mass(), 2.5);
        assert!(input.has_mass());
        // A new manual input reads Absolute, a null reference and the zero
        // offset.
        assert_eq!(
            input.position_type(),
            PointMassPositionTypes::AbsolutePointMassPositionType
        );
        assert_eq!(input.reference(), None);
        assert_eq!(input.offset(), Vector3::ZERO);
    }

    // -- automatic add (§11.1, §11.3) ------------------------------------------------

    #[test]
    fn add_automatic_stores_sources_and_defaults() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm
            .create_automatic_point_mass_input(vec![_body], vec![face, edge])
            .unwrap();

        let point_mass = pm.add(Some(&input), &r, &mut lcs).unwrap().clone();
        assert_eq!(
            point_mass.point_mass_type(),
            PointMassTypes::AutomaticPointMassType
        );
        assert_eq!(point_mass.name().unwrap(), "AutomaticPointMass1");
        assert_eq!(pm.count(), 1);
        // The source bodies and the entity set (the union for health).
        assert_eq!(point_mass.bodies(), &[_body]);
        assert_eq!(point_mass.entities(), &[_body, face, edge]);
        // A new automatic point mass reads isMassOverridden false,
        // hideSourceBodies false and its computed mass (0.0 in the port).
        assert!(!point_mass.is_mass_overridden());
        assert!(!point_mass.hide_source_bodies());
        assert_eq!(point_mass.mass().unwrap(), 0.0);
        // The location is the zero-vector fixture (no geometry in the port).
        assert_eq!(point_mass.location(), Vector3::ZERO);

        // A second automatic point mass gets the next running number.
        let input2 = pm
            .create_automatic_point_mass_input(vec![_body], vec![face])
            .unwrap();
        let second = pm.add(Some(&input2), &r, &mut lcs).unwrap().clone();
        assert_eq!(second.name().unwrap(), "AutomaticPointMass2");
        assert_eq!(pm.count(), 2);
    }

    #[test]
    fn add_automatic_rejections() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (mut r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let bad = ErrorCode::BadApiCall;

        // A null input fails.
        assert_eq!(pm.add(None, &r, &mut lcs).unwrap_err().code(), bad);

        // An input made for another study fails.
        let other = PointMasses::new(OwnerId(2), MODEL, StudyTypes::LinearStaticStressStudyType)
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        let err = pm.add(Some(&other), &r, &mut lcs).unwrap_err();
        assert_eq!(err.code(), bad);
        assert!(err.message().contains("different study"));

        // An input of an unknown class fails.
        let unknown = PointMassInput::new(PointMassTypes::UnknownPointMassType, owner());
        assert_eq!(
            pm.add(Some(&unknown), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // An empty bodies list fails.
        let mut emptied = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        emptied.set_bodies(vec![]);
        assert_eq!(
            pm.add(Some(&emptied), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // A body passed as an entity fails.
        let body_entity = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        let mut with_body_entity = body_entity;
        with_body_entity.set_entities(vec![body]);
        assert_eq!(
            pm.add(Some(&with_body_entity), &r, &mut lcs)
                .unwrap_err()
                .code(),
            bad
        );

        // A non-body source fails.
        let mut face_source = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        face_source.set_bodies(vec![face]);
        assert_eq!(
            pm.add(Some(&face_source), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // Geometry from another model does not resolve.
        let foreign = r.add_body_in_model(MODEL + 100);
        let foreign_input = pm
            .create_automatic_point_mass_input(vec![EntityRef::body(foreign)], vec![face])
            .unwrap();
        assert_eq!(
            pm.add(Some(&foreign_input), &r, &mut lcs)
                .unwrap_err()
                .code(),
            bad
        );

        // An overridden mass without a mass fails; a non-positive overridden
        // mass fails too.
        let mut overridden = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        overridden.set_is_mass_overridden(true);
        assert_eq!(
            pm.add(Some(&overridden), &r, &mut lcs).unwrap_err().code(),
            bad
        );
        let mut bad_mass = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        bad_mass.set_mass(0.0);
        assert_eq!(
            pm.add(Some(&bad_mass), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // The valid input still adds after all the rejections.
        let good = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        assert!(pm.add(Some(&good), &r, &mut lcs).is_ok());
    }

    #[test]
    fn automatic_refused_on_modal_study() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::ModalFrequenciesStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        let err = pm.add(Some(&input), &r, &mut lcs).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        // A manual point mass is still accepted on the same study.
        let manual = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        assert!(pm.add(Some(&manual), &r, &mut lcs).is_ok());
    }

    // -- the gravity unsuppress side effect (§11.1) -------------------------------

    #[test]
    fn add_unsuppresses_the_active_gravity_load() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();

        // Suppress the active load case's gravity load.
        let gravity_was_live = {
            let loads = lcs.items_mut()[0].loads_mut();
            assert_eq!(loads.count(), 1);
            loads.items_mut()[0].set_suppressed(true).unwrap();
            loads.items_mut()[0].is_suppressed()
        };
        assert!(gravity_was_live);

        // Adding a point mass unsuppresses it.
        let input = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();
        assert!(!lcs.item(0).unwrap().loads().items()[0].is_suppressed());

        // A manual add runs the same side effect.
        lcs.items_mut()[0].loads_mut().items_mut()[0]
            .set_suppressed(true)
            .unwrap();
        let manual = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&manual), &r, &mut lcs).unwrap();
        assert!(!lcs.item(0).unwrap().loads().items()[0].is_suppressed());
    }

    #[test]
    fn add_without_an_active_load_case_succeeds() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        // No load case was ever initialized: no active load case, no gravity.
        let mut lcs = LoadCases::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let input = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        assert!(pm.add(Some(&input), &r, &mut lcs).is_ok());
    }

    // -- manual add (§11.1, §11.3) -----------------------------------------------------

    #[test]
    fn add_manual_stores_and_defaults() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm
            .create_manual_point_mass_input(vec![face, edge], 4.2)
            .unwrap();

        let point_mass = pm.add(Some(&input), &r, &mut lcs).unwrap().clone();
        assert_eq!(
            point_mass.point_mass_type(),
            PointMassTypes::ManualPointMassType
        );
        assert_eq!(point_mass.name().unwrap(), "ManualPointMass1");
        assert_eq!(point_mass.entities(), &[face, edge]);
        assert_eq!(point_mass.mass().unwrap(), 4.2);
        // The manual defaults.
        assert_eq!(
            point_mass.position_type(),
            PointMassPositionTypes::AbsolutePointMassPositionType
        );
        assert_eq!(point_mass.reference(), None);
        assert_eq!(point_mass.offset(), Vector3::ZERO);
        assert!(point_mass.bodies().is_empty());
        // A second manual point mass gets the next running number of its kind,
        // independent of the automatic counter.
        let input2 = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        let second = pm.add(Some(&input2), &r, &mut lcs).unwrap().clone();
        assert_eq!(second.name().unwrap(), "ManualPointMass2");
    }

    #[test]
    fn add_manual_rejections() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let bad = ErrorCode::BadApiCall;

        // A body as an entity fails.
        let body_entity = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        let mut with_body = body_entity;
        with_body.set_entities(vec![body]);
        assert_eq!(
            pm.add(Some(&with_body), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // An empty entity list fails.
        let mut emptied = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        emptied.set_entities(vec![]);
        assert_eq!(
            pm.add(Some(&emptied), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // A manual input without a mass fails at add (directly built input).
        let mut no_mass = PointMassInput::new(PointMassTypes::ManualPointMassType, owner());
        no_mass.set_entities(vec![face]);
        assert_eq!(
            pm.add(Some(&no_mass), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // A non-finite or non-positive mass fails (the factory already
        // rejects them; a directly built input reaches add).
        let mut zero_mass = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        zero_mass.set_mass(0.0);
        assert_eq!(
            pm.add(Some(&zero_mass), &r, &mut lcs).unwrap_err().code(),
            bad
        );
        let mut nan_mass = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        nan_mass.set_mass(f64::NAN);
        assert_eq!(
            pm.add(Some(&nan_mass), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // Reference position type without a reference fails.
        let mut reference_type = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        reference_type.set_position_type(PointMassPositionTypes::ReferencePointMassPositionType);
        assert_eq!(
            pm.add(Some(&reference_type), &r, &mut lcs)
                .unwrap_err()
                .code(),
            bad
        );

        // A body as the reference fails.
        let mut body_reference = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        body_reference.set_position_type(PointMassPositionTypes::ReferencePointMassPositionType);
        body_reference.set_reference(Some(body));
        assert_eq!(
            pm.add(Some(&body_reference), &r, &mut lcs)
                .unwrap_err()
                .code(),
            bad
        );

        // A non-finite offset fails.
        let mut bad_offset = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        bad_offset.set_offset(Vector3::new(1.0, f64::NAN, 0.0));
        assert_eq!(
            pm.add(Some(&bad_offset), &r, &mut lcs).unwrap_err().code(),
            bad
        );

        // The valid input with a Reference position still adds.
        let mut good = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        good.set_position_type(PointMassPositionTypes::ReferencePointMassPositionType);
        good.set_reference(Some(face));
        good.set_offset(Vector3::new(0.0, 0.0, 1.5));
        let added = pm.add(Some(&good), &r, &mut lcs).unwrap().clone();
        assert_eq!(
            added.position_type(),
            PointMassPositionTypes::ReferencePointMassPositionType
        );
        assert_eq!(added.reference(), Some(face));
        assert_eq!(added.offset(), Vector3::new(0.0, 0.0, 1.5));
    }

    // -- object members (§11.3) ---------------------------------------------------------

    #[test]
    fn mass_rules() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();

        // Manual: the mass reads back; invalid values fail with code 3.
        let manual = pm.create_manual_point_mass_input(vec![face], 2.0).unwrap();
        pm.add(Some(&manual), &r, &mut lcs).unwrap();
        let point_mass = &mut pm.items_mut()[0];
        assert_eq!(point_mass.mass().unwrap(), 2.0);
        for invalid in [0.0, -1.0, -2.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                point_mass.set_mass(invalid).unwrap_err().code(),
                ErrorCode::BadApiCall
            );
        }
        assert_eq!(point_mass.mass().unwrap(), 2.0);
        assert!(point_mass.set_mass(5.5).unwrap());
        assert_eq!(point_mass.mass().unwrap(), 5.5);

        // Automatic: setting the mass also makes isMassOverridden true.
        let mut pm2 = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let input = pm2
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        pm2.add(Some(&input), &r, &mut lcs).unwrap();
        let automatic = &mut pm2.items_mut()[0];
        assert!(!automatic.is_mass_overridden());
        assert!(automatic.set_mass(3.0).unwrap());
        assert!(automatic.is_mass_overridden());
        assert_eq!(automatic.mass().unwrap(), 3.0);

        // A fresh automatic point mass with the computed-mass fixture (0.0):
        // the override cannot be turned on.
        let mut pm3 = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let input3 = pm3
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        pm3.add(Some(&input3), &r, &mut lcs).unwrap();
        let automatic3 = &mut pm3.items_mut()[0];
        // Mass 0.0 (computed fixture): the override cannot be turned on.
        assert!(!automatic3.set_is_mass_overridden(true).unwrap());
        assert!(!automatic3.is_mass_overridden());
        // Set a mass (which overrides), then turn the override off: the mass
        // restores to the computed fixture.
        assert!(automatic3.set_mass(7.0).unwrap());
        assert!(automatic3.is_mass_overridden());
        assert!(automatic3.set_is_mass_overridden(false).unwrap());
        assert!(!automatic3.is_mass_overridden());
        assert_eq!(automatic3.mass().unwrap(), 0.0);
    }

    #[test]
    fn name_suppression_visibility_rules() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        let point_mass = &mut pm.items_mut()[0];
        // An empty name fails with code 3; a rename reads back verbatim.
        assert_eq!(
            point_mass.set_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(point_mass.set_name("Mass A").unwrap());
        assert_eq!(point_mass.name().unwrap(), "Mass A");
        // Suppression and visibility.
        assert!(point_mass.set_suppressed(true).unwrap());
        assert!(point_mass.is_suppressed());
        assert!(point_mass.set_visible(false).unwrap());
        assert!(!point_mass.is_visible());
    }

    #[test]
    fn manual_position_and_reference_rules() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        let point_mass = &mut pm.items_mut()[0];
        // Reference without a reference returns false and keeps Absolute.
        assert!(
            !point_mass
                .set_position_type(PointMassPositionTypes::ReferencePointMassPositionType)
                .unwrap()
        );
        assert_eq!(
            point_mass.position_type(),
            PointMassPositionTypes::AbsolutePointMassPositionType
        );

        // A valid reference then accepts the Reference position type.
        assert!(point_mass.set_reference(Some(face)).unwrap());
        assert!(
            point_mass
                .set_position_type(PointMassPositionTypes::ReferencePointMassPositionType)
                .unwrap()
        );
        assert_eq!(
            point_mass.position_type(),
            PointMassPositionTypes::ReferencePointMassPositionType
        );

        // A body reference fails with code 3.
        let body_ref = EntityRef::body(1);
        assert_eq!(
            point_mass.set_reference(Some(body_ref)).unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        // Setting null clears the reference, switches to Absolute and keeps
        // the current offset numbers.
        assert!(point_mass.set_offset(Vector3::new(1.0, 2.0, 3.0)).unwrap());
        assert!(point_mass.set_reference(None).unwrap());
        assert_eq!(point_mass.reference(), None);
        assert_eq!(
            point_mass.position_type(),
            PointMassPositionTypes::AbsolutePointMassPositionType
        );
        assert_eq!(point_mass.offset(), Vector3::new(1.0, 2.0, 3.0));

        // A non-finite offset fails with code 3.
        assert_eq!(
            point_mass
                .set_offset(Vector3::new(f64::INFINITY, 0.0, 0.0))
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(point_mass.offset(), Vector3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn automatic_bodies_get_set() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm
            .create_automatic_point_mass_input(vec![body], vec![face])
            .unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        let point_mass = &mut pm.items_mut()[0];
        assert_eq!(point_mass.bodies(), &[body]);
        // The bodies member is get/set (no validation documented beyond the
        // deleted object).
        assert!(point_mass.set_bodies(vec![]).unwrap());
        assert!(point_mass.bodies().is_empty());
        // The hide-source flag.
        assert!(!point_mass.hide_source_bodies());
        assert!(point_mass.set_hide_source_bodies(true).unwrap());
        assert!(point_mass.hide_source_bodies());
    }

    #[test]
    fn health_follows_suppression_and_geometry_loss() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (mut r, body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        // Live references: not excluded.
        assert_ne!(
            pm.item(0).unwrap().health_status(&r),
            HealthStatuses::ExcludedHealthStatus
        );
        // Suppressed: Excluded.
        pm.items_mut()[0].set_suppressed(true).unwrap();
        assert_eq!(
            pm.item(0).unwrap().health_status(&r),
            HealthStatuses::ExcludedHealthStatus
        );
        // Removing the target body loses the references: Invalid (§11 test
        // ...HealthAfterGeometryLoss).
        pm.items_mut()[0].set_suppressed(false).unwrap();
        r.remove_body(body.body);
        assert_eq!(
            pm.item(0).unwrap().health_status(&r),
            HealthStatuses::InvalidHealthStatus
        );
    }

    #[test]
    fn delete_me_rules() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        assert!(pm.items_mut()[0].delete_me().unwrap());
        // A deleted point mass is no longer found.
        assert_eq!(pm.count(), 0);
        assert!(pm.item(0).is_err());
        assert!(pm.item_by_name("ManualPointMass1").unwrap().is_none());

        // After deletion, mass, name and deleteMe on the stale handle fail
        // with code 4 (§11).
        let deleted = &mut pm.items_mut()[0];
        assert_eq!(
            deleted.mass().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.name().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.delete_me().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.set_name("X").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.set_mass(1.0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    #[test]
    fn collection_rules() {
        let mut pm = PointMasses::new(owner(), MODEL, StudyTypes::LinearStaticStressStudyType);
        let (r, _body, face, _edge, _vertex) = fixture();
        let mut lcs = load_cases();
        let input = pm.create_manual_point_mass_input(vec![face], 1.0).unwrap();
        pm.add(Some(&input), &r, &mut lcs).unwrap();

        // item raises when the index is out of range.
        assert_eq!(pm.item(1).unwrap_err().code(), ErrorCode::BadApiCall);
        // itemByName: an empty name fails; no match returns null without an
        // error; the match is case-sensitive.
        assert_eq!(
            pm.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(pm.item_by_name("ManualPointMass2").unwrap().is_none());
        assert!(pm.item_by_name("manualpointmass1").unwrap().is_none());
        assert!(pm.item_by_name("ManualPointMass1").unwrap().is_some());
        // The collection's browser visibility.
        assert!(pm.is_visible());
        assert!(pm.set_visible(false).unwrap());
        assert!(!pm.is_visible());

        // A deleted collection fails with code 4.
        pm.set_deleted();
        assert_eq!(
            pm.item(0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            pm.item_by_name("ManualPointMass1").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            pm.add(Some(&input), &r, &mut lcs).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }
}
