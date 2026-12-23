//! Contact objects and the per-study contact collections (§9).
//!
//! One [`Contact`] struct carrying the [`ContactTypes`] discriminator, like
//! [`crate::constraints::Constraint`] and [`crate::loads::Load`]. The §9.1
//! `autoGenerate` merge rule is modelled as it is traced: result pairs are
//! matched against the stored contacts (forward test first, either order),
//! matched pairs are consumed, unmatched non-manual contacts are deleted,
//! manual contacts survive and the remaining pairs become new contacts with
//! the study's default automatic contact type (or automatic connectors when
//! the pair's flag is set).

use std::collections::BTreeSet;

use crate::constraints::OwnerId;
use crate::enums::{ContactTypes, HealthStatuses, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::reference::{EntityKind, EntityRef, EntityRegistry, object_health};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// One result pair of the automatic contact detection (§9.1): the job's
/// contacts output is a list of body pairs, each pair two object paths plus a
/// flag. The flag marks the pairs that become automatic connectors instead of
/// new contacts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoContactPair {
    /// The first object path of the pair.
    pub primary: EntityRef,
    /// The second object path of the pair.
    pub secondary: EntityRef,
    /// The pair's flag: true -> automatic connector, false -> a new contact.
    pub connector: bool,
}

/// The contact input (§9.2): the factory sets the type, the symmetry flag,
/// the activation distance and (for separation) the friction coefficient;
/// those members are read-only afterwards.
#[derive(Debug, Clone)]
pub struct ContactInput {
    kind: ContactTypes,
    is_symmetric: bool,
    max_activation_distance: Option<f64>,
    coefficient_of_static_friction: Option<f64>,
    primary: Vec<EntityRef>,
    secondary: Vec<EntityRef>,
    // The advanced OptionalDouble properties (§9.2); None is the empty
    // OptionalDouble, which means automatic.
    stiffness_factor: Option<f64>,
    thermal_conductance: Option<f64>,
    penetration_surface_offset: Option<f64>,
    max_allowable_penetration: Option<f64>,
    frictional_stiffness_for_stick: Option<f64>,
    max_radial_activation_distance: Option<f64>,
    max_normal_activation_distance: Option<f64>,
}

impl ContactInput {
    fn new(
        kind: ContactTypes,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
        coefficient_of_static_friction: Option<f64>,
    ) -> Self {
        Self {
            kind,
            is_symmetric,
            max_activation_distance,
            coefficient_of_static_friction,
            primary: Vec::new(),
            secondary: Vec::new(),
            stiffness_factor: None,
            thermal_conductance: None,
            penetration_surface_offset: None,
            max_allowable_penetration: None,
            frictional_stiffness_for_stick: None,
            max_radial_activation_distance: None,
            max_normal_activation_distance: None,
        }
    }

    /// `type`: the kind the factory created the input for.
    #[must_use]
    pub const fn kind(&self) -> ContactTypes {
        self.kind
    }

    /// `isSymmetric`: true checks both surfaces for penetration, false only
    /// one side (§9.1).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isAutoMaxActivationDistance`: a null or omitted `maxActivationDistance`
    /// on any factory means automatic activation distance (§9.1).
    #[must_use]
    pub const fn is_auto_max_activation_distance(&self) -> bool {
        self.max_activation_distance.is_none()
    }

    /// `maxActivationDistance`; None is the automatic distance.
    #[must_use]
    pub const fn max_activation_distance(&self) -> Option<f64> {
        self.max_activation_distance
    }

    /// `coefficientOfStaticFriction`; null lets the solver choose (§9.1).
    #[must_use]
    pub const fn coefficient_of_static_friction(&self) -> Option<f64> {
        self.coefficient_of_static_friction
    }

    /// `primaryEntities`: get/set with the face rules of `add` — the set must
    /// be non-empty faces of a single body that exist in the registry.
    pub fn primary_entities(&self) -> &[EntityRef] {
        &self.primary
    }
    pub fn set_primary_entities(
        &mut self,
        refs: Vec<EntityRef>,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        check_one_side(&refs, registry)?;
        self.primary = refs;
        Ok(true)
    }

    /// `secondaryEntities`: the same rules as `primaryEntities`.
    pub fn secondary_entities(&self) -> &[EntityRef] {
        &self.secondary
    }
    pub fn set_secondary_entities(
        &mut self,
        refs: Vec<EntityRef>,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        check_one_side(&refs, registry)?;
        self.secondary = refs;
        Ok(true)
    }

    /// The advanced properties (§9.2): all OptionalDouble, empty means
    /// automatic. The input setters run no parameter checks; the checks are
    /// the contact setters' (§9.3).
    pub const fn stiffness_factor(&self) -> Option<f64> {
        self.stiffness_factor
    }
    pub const fn set_stiffness_factor(&mut self, v: Option<f64>) {
        self.stiffness_factor = v;
    }
    pub const fn thermal_conductance(&self) -> Option<f64> {
        self.thermal_conductance
    }
    pub const fn set_thermal_conductance(&mut self, v: Option<f64>) {
        self.thermal_conductance = v;
    }
    pub const fn penetration_surface_offset(&self) -> Option<f64> {
        self.penetration_surface_offset
    }
    pub const fn set_penetration_surface_offset(&mut self, v: Option<f64>) {
        self.penetration_surface_offset = v;
    }
    pub const fn max_allowable_penetration(&self) -> Option<f64> {
        self.max_allowable_penetration
    }
    pub const fn set_max_allowable_penetration(&mut self, v: Option<f64>) {
        self.max_allowable_penetration = v;
    }
    pub const fn frictional_stiffness_for_stick(&self) -> Option<f64> {
        self.frictional_stiffness_for_stick
    }
    pub const fn set_frictional_stiffness_for_stick(&mut self, v: Option<f64>) {
        self.frictional_stiffness_for_stick = v;
    }
    pub const fn max_radial_activation_distance(&self) -> Option<f64> {
        self.max_radial_activation_distance
    }
    pub const fn set_max_radial_activation_distance(&mut self, v: Option<f64>) {
        self.max_radial_activation_distance = v;
    }
    pub const fn max_normal_activation_distance(&self) -> Option<f64> {
        self.max_normal_activation_distance
    }
    pub const fn set_max_normal_activation_distance(&mut self, v: Option<f64>) {
        self.max_normal_activation_distance = v;
    }
}

/// One face side of a contact (§9.1 `add` rules): non-empty, all faces, all
/// faces of a single body, every face present in the registry.
fn check_one_side(refs: &[EntityRef], registry: &EntityRegistry) -> Result<(), SimError> {
    if refs.is_empty() {
        return Err(bad_api("both entity sets must be non-empty"));
    }
    let mut body: Option<u32> = None;
    for e in refs {
        if e.kind != EntityKind::Face {
            return Err(bad_api("all contact entities must be faces"));
        }
        if !registry.contains(e) {
            return Err(bad_api("the contact entity is not valid"));
        }
        match body {
            None => body = Some(e.body),
            Some(b) if b != e.body => {
                return Err(bad_api("each contact side must belong to a single body"));
            }
            _ => {}
        }
    }
    Ok(())
}

/// The `add` / `setEntities` entity rules (§9.1, §9.3): both sides follow
/// [`check_one_side`] and the two sets must not share a face.
fn check_contact_entity_sets(
    primary: &[EntityRef],
    secondary: &[EntityRef],
    registry: &EntityRegistry,
) -> Result<(), SimError> {
    check_one_side(primary, registry)?;
    check_one_side(secondary, registry)?;
    if primary.iter().any(|p| secondary.contains(p)) {
        return Err(bad_api("the two sets must not share a face"));
    }
    Ok(())
}

/// The document isolation state (§9.3): the bodies hidden by the most recent
/// `isolate()` call. `unisolate()` acts on this shared state, so calling it on
/// any contact gives the same result.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IsolationState {
    hidden: BTreeSet<u32>,
}

impl IsolationState {
    /// An empty state: nothing is isolated.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether nothing is isolated.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.hidden.is_empty()
    }

    /// The hidden bodies, in id order.
    pub fn hidden(&self) -> impl Iterator<Item = u32> + '_ {
        self.hidden.iter().copied()
    }

    /// Whether a body is hidden by the current isolation.
    #[must_use]
    pub fn is_hidden(&self, body: u32) -> bool {
        self.hidden.contains(&body)
    }
}

/// A contact (§9.3): the two face sets, the type and the parameters. The
/// `OptionalDouble` members are modelled as `Option<f64>`; None is the empty
/// OptionalDouble (automatic).
#[derive(Debug, Clone)]
pub struct Contact {
    pub(crate) name: String,
    pub(crate) kind: ContactTypes,
    pub(crate) primary: Vec<EntityRef>,
    pub(crate) secondary: Vec<EntityRef>,
    pub(crate) is_manual: bool,
    pub(crate) suppressed: bool,
    /// The study the contact belongs to; the study-type restrictions of §9.3
    /// gate the setters and the parameter reads.
    pub(crate) study_type: StudyTypes,
    pub(crate) is_symmetric: bool,
    pub(crate) is_auto_max_activation_distance: bool,
    pub(crate) max_activation_distance: Option<f64>,
    pub(crate) coefficient_of_static_friction: Option<f64>,
    pub(crate) stiffness_factor: Option<f64>,
    pub(crate) thermal_conductance: Option<f64>,
    pub(crate) penetration_surface_offset: Option<f64>,
    pub(crate) max_allowable_penetration: Option<f64>,
    pub(crate) frictional_stiffness_for_stick: Option<f64>,
    pub(crate) max_radial_activation_distance: Option<f64>,
    pub(crate) max_normal_activation_distance: Option<f64>,
    pub(crate) deleted: bool,
}

impl Contact {
    /// Builds a contact from the parts; used by the manual `add` path and by
    /// the `autoGenerate` merge (§9.1).
    fn build(
        name: String,
        kind: ContactTypes,
        primary: Vec<EntityRef>,
        secondary: Vec<EntityRef>,
        is_manual: bool,
        study_type: StudyTypes,
    ) -> Self {
        Self {
            name,
            kind,
            primary,
            secondary,
            is_manual,
            suppressed: false,
            study_type,
            is_symmetric: false,
            is_auto_max_activation_distance: true,
            max_activation_distance: None,
            coefficient_of_static_friction: None,
            stiffness_factor: None,
            thermal_conductance: None,
            penetration_surface_offset: None,
            max_allowable_penetration: None,
            frictional_stiffness_for_stick: None,
            max_radial_activation_distance: None,
            max_normal_activation_distance: None,
            deleted: false,
        }
    }

    /// Builds a manual contact from a §9.2 input: the factory members are
    /// copied, the advanced properties keep the input's values.
    fn from_input(name: String, input: &ContactInput, study_type: StudyTypes) -> Self {
        let mut c = Self::build(
            name,
            input.kind,
            input.primary.clone(),
            input.secondary.clone(),
            true,
            study_type,
        );
        c.is_symmetric = input.is_symmetric;
        c.is_auto_max_activation_distance = input.is_auto_max_activation_distance();
        c.max_activation_distance = input.max_activation_distance;
        c.coefficient_of_static_friction = input.coefficient_of_static_friction;
        c.stiffness_factor = input.stiffness_factor;
        c.thermal_conductance = input.thermal_conductance;
        c.penetration_surface_offset = input.penetration_surface_offset;
        c.max_allowable_penetration = input.max_allowable_penetration;
        c.frictional_stiffness_for_stick = input.frictional_stiffness_for_stick;
        c.max_radial_activation_distance = input.max_radial_activation_distance;
        c.max_normal_activation_distance = input.max_normal_activation_distance;
        c
    }

    // -- ContactBase members (§9.3) ----------------------------------------------

    /// `name`: get/set; the empty name fails (§9.3).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        if name.is_empty() {
            return Err(bad_api("the name must not be empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `entities`: the union of the primary and secondary sets (§9.3).
    #[must_use]
    pub fn entities(&self) -> Vec<EntityRef> {
        let mut v = self.primary.clone();
        v.extend(self.secondary.iter().cloned());
        v
    }

    /// `type`: the [`ContactTypes`] kind.
    #[must_use]
    pub const fn kind(&self) -> ContactTypes {
        self.kind
    }

    /// `isManual`: false for auto-generated contacts (§9.1).
    #[must_use]
    pub const fn is_manual(&self) -> bool {
        self.is_manual
    }

    /// `primaryEntities` / `secondaryEntities`: the two face sets.
    #[must_use]
    pub fn primary_entities(&self) -> &[EntityRef] {
        &self.primary
    }
    #[must_use]
    pub fn secondary_entities(&self) -> &[EntityRef] {
        &self.secondary
    }

    /// `isSuppressed`: get/set; the set returns false when suppression is
    /// unsupported — no contact kind is documented as unsupported, so the set
    /// always succeeds (§9.3).
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }
    pub fn set_is_suppressed(&mut self, v: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        self.suppressed = v;
        Ok(true)
    }

    /// `deleteMe`: returns false for automatic contacts — they cannot be
    /// deleted, only suppressed (§9.3). A manual contact is deleted; contact
    /// deletions are undoable (§9.3, test `ContactDeleteUndoRestore`).
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        if !self.is_manual {
            return Ok(false);
        }
        self.deleted = true;
        Ok(true)
    }

    /// `healthStatus` (§1.2): a suppressed contact reports Excluded; otherwise
    /// the re-resolution rule over the union of the two face sets.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> HealthStatuses {
        object_health(&self.entities(), registry, self.suppressed)
    }

    // -- parameter getters (§9.3) ---------------------------------------------------

    /// `isSymmetric`.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isAutoMaxActivationDistance`.
    #[must_use]
    pub const fn is_auto_max_activation_distance(&self) -> bool {
        self.is_auto_max_activation_distance
    }

    /// `stiffnessFactor` (all study types).
    #[must_use]
    pub const fn stiffness_factor(&self) -> Option<f64> {
        self.stiffness_factor
    }

    /// `coefficientOfStaticFriction`: applies to Static Stress and Thermal
    /// Stress only; on other study types it reads as null (§9.3).
    #[must_use]
    pub fn coefficient_of_static_friction(&self) -> Option<f64> {
        if matches!(
            self.study_type,
            StudyTypes::LinearStaticStressStudyType | StudyTypes::ThermalStressStudyType
        ) {
            self.coefficient_of_static_friction
        } else {
            None
        }
    }

    /// `maxActivationDistance`.
    #[must_use]
    pub const fn max_activation_distance(&self) -> Option<f64> {
        self.max_activation_distance
    }

    /// `thermalConductance`: Thermal and Thermal Stress only; on other study
    /// types it reads as null (§9.3).
    #[must_use]
    pub fn thermal_conductance(&self) -> Option<f64> {
        if matches!(
            self.study_type,
            StudyTypes::ThermalStudyType | StudyTypes::ThermalStressStudyType
        ) {
            self.thermal_conductance
        } else {
            None
        }
    }

    /// `penetrationSurfaceOffset` (all study types); a negative offset is
    /// accepted and reads back (§9.3).
    #[must_use]
    pub const fn penetration_surface_offset(&self) -> Option<f64> {
        self.penetration_surface_offset
    }

    /// `maxAllowablePenetration`: Static Stress and Thermal Stress only; on
    /// other study types it reads as null (§9.3).
    #[must_use]
    pub fn max_allowable_penetration(&self) -> Option<f64> {
        if matches!(
            self.study_type,
            StudyTypes::LinearStaticStressStudyType | StudyTypes::ThermalStressStudyType
        ) {
            self.max_allowable_penetration
        } else {
            None
        }
    }

    /// `frictionalStiffnessForStick`: not Thermal; on a thermal study it reads
    /// as null (§9.3).
    #[must_use]
    pub fn frictional_stiffness_for_stick(&self) -> Option<f64> {
        if self.study_type == StudyTypes::ThermalStudyType {
            None
        } else {
            self.frictional_stiffness_for_stick
        }
    }

    /// `maxRadialActivationDistance` (all study and contact types).
    #[must_use]
    pub const fn max_radial_activation_distance(&self) -> Option<f64> {
        self.max_radial_activation_distance
    }

    /// `maxNormalActivationDistance` (all study and contact types).
    #[must_use]
    pub const fn max_normal_activation_distance(&self) -> Option<f64> {
        self.max_normal_activation_distance
    }

    // -- type-changing setters (§9.3) ------------------------------------------------

    /// `setToBonded(isSymmetric, maxActivationDistance = null)`: one
    /// transaction. A negative activation distance fails and changes nothing;
    /// a null distance turns the automatic distance back on.
    pub fn set_to_bonded(
        &mut self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_activation_distance)?;
        self.kind = ContactTypes::BondedContactType;
        self.apply_distance(is_symmetric, max_activation_distance);
        Ok(true)
    }

    /// `setToSeparation(isSymmetric, maxActivationDistance = null,
    /// coefficientOfStaticFriction = null)`: a negative distance or friction
    /// fails and changes nothing; a null friction clears the user value.
    pub fn set_to_separation(
        &mut self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
        coefficient_of_static_friction: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_activation_distance)?;
        if let Some(v) = coefficient_of_static_friction
            && v < 0.0
        {
            return Err(bad_api("the friction coefficient must not be negative"));
        }
        self.kind = ContactTypes::SeparationContactType;
        self.apply_distance(is_symmetric, max_activation_distance);
        self.coefficient_of_static_friction = coefficient_of_static_friction;
        Ok(true)
    }

    /// `setToSliding(isSymmetric, maxActivationDistance = null)`.
    pub fn set_to_sliding(
        &mut self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_activation_distance)?;
        self.kind = ContactTypes::SlidingContactType;
        self.apply_distance(is_symmetric, max_activation_distance);
        Ok(true)
    }

    /// `setToRough(isSymmetric, maxActivationDistance = null)`.
    pub fn set_to_rough(
        &mut self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_activation_distance)?;
        self.kind = ContactTypes::RoughContactType;
        self.apply_distance(is_symmetric, max_activation_distance);
        Ok(true)
    }

    /// `setToOffsetBonded(isSymmetric, maxActivationDistance = null)`.
    pub fn set_to_offset_bonded(
        &mut self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_activation_distance)?;
        self.kind = ContactTypes::OffsetBondedContactType;
        self.apply_distance(is_symmetric, max_activation_distance);
        Ok(true)
    }

    fn apply_distance(&mut self, is_symmetric: bool, max_activation_distance: Option<f64>) {
        self.is_symmetric = is_symmetric;
        match max_activation_distance {
            None => {
                self.is_auto_max_activation_distance = true;
                self.max_activation_distance = None;
            }
            Some(v) => {
                self.is_auto_max_activation_distance = false;
                self.max_activation_distance = Some(v);
            }
        }
    }

    // -- parameter setters that keep the type (§9.3) ----------------------------------

    /// `setActivationDistances(maxRadialActivationDistance,
    /// maxNormalActivationDistance)`: both parameters are required, either may
    /// be null to clear it; it applies to all study and contact types. A
    /// negative distance fails and changes nothing.
    pub fn set_activation_distances(
        &mut self,
        max_radial_activation_distance: Option<f64>,
        max_normal_activation_distance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        check_activation_distance(max_radial_activation_distance)?;
        check_activation_distance(max_normal_activation_distance)?;
        self.max_radial_activation_distance = max_radial_activation_distance;
        self.max_normal_activation_distance = max_normal_activation_distance;
        Ok(true)
    }

    /// `setContactStiffness(stiffnessFactor, penetrationSurfaceOffset,
    /// maxAllowablePenetration = null, frictionalStiffnessForStick = null)`:
    /// the penetration limit is ignored outside Static Stress and Thermal
    /// Stress; the stick stiffness is ignored on Thermal (§9.3). A negative
    /// stiffness factor, maximum allowable penetration or stick stiffness
    /// fails and changes nothing; a negative penetration surface offset is
    /// accepted (§9.3).
    #[allow(clippy::too_many_arguments)]
    pub fn set_contact_stiffness(
        &mut self,
        stiffness_factor: f64,
        penetration_surface_offset: f64,
        max_allowable_penetration: Option<f64>,
        frictional_stiffness_for_stick: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        if stiffness_factor < 0.0 {
            return Err(bad_api("the stiffness factor must not be negative"));
        }
        if let Some(v) = max_allowable_penetration
            && v < 0.0
        {
            return Err(bad_api(
                "the maximum allowable penetration must not be negative",
            ));
        }
        if let Some(v) = frictional_stiffness_for_stick
            && v < 0.0
        {
            return Err(bad_api("the stick stiffness must not be negative"));
        }
        self.stiffness_factor = Some(stiffness_factor);
        self.penetration_surface_offset = Some(penetration_surface_offset);
        // The penetration limit is ignored outside Static Stress and Thermal
        // Stress (§9.3): the setting has no effect there.
        if matches!(
            self.study_type,
            StudyTypes::LinearStaticStressStudyType | StudyTypes::ThermalStressStudyType
        ) {
            self.max_allowable_penetration = max_allowable_penetration;
        }
        // The stick stiffness is ignored on Thermal (§9.3).
        if self.study_type != StudyTypes::ThermalStudyType {
            self.frictional_stiffness_for_stick = frictional_stiffness_for_stick;
        }
        Ok(true)
    }

    /// `setThermalConductance(thermalConductance)`: on a study type without
    /// thermal conductance it returns true but has no effect (§9.3).
    pub fn set_thermal_conductance(
        &mut self,
        thermal_conductance: Option<f64>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        if !matches!(
            self.study_type,
            StudyTypes::ThermalStudyType | StudyTypes::ThermalStressStudyType
        ) {
            return Ok(true);
        }
        self.thermal_conductance = thermal_conductance;
        Ok(true)
    }

    /// `setEntities(primaryEntities, secondaryEntities)`: manual contacts
    /// only — on an automatic contact it returns false (§9.3). Both sets must
    /// be non-empty and follow the rules of `add`; the type and the parameters
    /// are kept. A failed edit keeps the old entities.
    pub fn set_entities(
        &mut self,
        primary: Vec<EntityRef>,
        secondary: Vec<EntityRef>,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.not_event_study()?;
        if !self.is_manual {
            return Ok(false);
        }
        check_contact_entity_sets(&primary, &secondary, registry)?;
        self.primary = primary;
        self.secondary = secondary;
        Ok(true)
    }

    /// `isolate()`: hides every body the contact does not reference; only the
    /// most recent `isolate()` call is reflected (§9.3). Returns true when the
    /// request succeeded.
    pub fn isolate(
        &mut self,
        state: &mut IsolationState,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let referenced: BTreeSet<u32> = self.entities().iter().map(|e| e.body).collect();
        state.hidden = registry
            .bodies()
            .filter(|b| !referenced.contains(b))
            .collect();
        Ok(true)
    }

    /// `unisolate()`: restores the visibility from before the last isolate. It
    /// acts on the document's isolation state, so calling it on any contact
    /// gives the same result; calling it again, or with nothing isolated, is
    /// undefined and may do nothing (§9.3) — modelled as a no-op success.
    pub fn unisolate(&mut self, state: &mut IsolationState) -> Result<bool, SimError> {
        self.not_deleted()?;
        state.hidden.clear();
        Ok(true)
    }

    // -- internals --------------------------------------------------------------------

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the contact has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// The event-simulation gate (§9.3): dynamic and quasi-static studies
    /// report `UnknownStudyType` and refuse every contact setter with code 3;
    /// only the base read operations work.
    fn not_event_study(&self) -> Result<(), SimError> {
        if self.study_type == StudyTypes::UnknownStudyType {
            Err(bad_api(
                "contact management is refused on event simulation studies",
            ))
        } else {
            Ok(())
        }
    }
}

/// The activation-distance parameter check (§9.3): a negative value fails;
/// null is the automatic/clear value.
fn check_activation_distance(v: Option<f64>) -> Result<(), SimError> {
    if let Some(v) = v
        && v < 0.0
    {
        return Err(bad_api("the activation distance must not be negative"));
    }
    Ok(())
}

/// The pre-creation pair check of §9.1: whether a generated pair is swapped so the
/// face side becomes primary. It swaps only when both bodies resolve, at least one
/// of them is a sheet body (solid/sheet, sheet/solid or sheet/sheet), and the first
/// entity is an edge while the second is a face; every other pair keeps its order.
fn check_default_primary_secondary(
    primary: EntityRef,
    secondary: EntityRef,
    registry: &EntityRegistry,
) -> bool {
    if registry.model_of(primary.body).is_none() || registry.model_of(secondary.body).is_none() {
        return false;
    }
    let any_sheet = registry.is_sheet_body(primary.body) || registry.is_sheet_body(secondary.body);
    any_sheet && primary.kind == EntityKind::Edge && secondary.kind == EntityKind::Face
}

/// One study's contact collection (§9.1).
#[derive(Debug)]
pub struct Contacts {
    pub(crate) owner: OwnerId,
    pub(crate) model: u32,
    pub(crate) study_type: StudyTypes,
    /// Whether the study type supports automatic contacts; the others make
    /// `autoGenerate` fail code 3 (§9.1).
    pub(crate) auto_contacts_supported: bool,
    /// The study's default automatic contact type: `BondedContactType`
    /// (`SimBonded`) unless the general settings provide another (§9.1).
    pub(crate) default_auto_contact_type: ContactTypes,
    /// Any job for the study in progress makes `autoGenerate` fail code 3
    /// (§9.1).
    pub(crate) job_in_progress: bool,
    pub(crate) contacts: Vec<Contact>,
    /// The running counter of the "Contact" + number default names. The spec
    /// has no default-name text for contacts; this is the port fixture, the
    /// same convention as the load names.
    pub(crate) name_counter: u32,
    /// The change mark of §9.1 rule (5): set when `autoGenerate` deleted or
    /// added anything, so the study's results go out of date (§5.2).
    pub(crate) changed: bool,
    /// The pairs the merge turned into automatic connectors (§9.1 rule (4)).
    pub(crate) auto_connectors: Vec<(EntityRef, EntityRef)>,
    /// Set when the owning study was deleted (§5.1): every call on the
    /// collection then fails with code 4.
    pub(crate) deleted: bool,
}

impl Contacts {
    /// Creates a collection owned by `owner` for a study of the given type.
    pub fn new(
        owner: OwnerId,
        model: u32,
        study_type: StudyTypes,
        auto_contacts_supported: bool,
        default_auto_contact_type: ContactTypes,
    ) -> Self {
        Self {
            owner,
            model,
            study_type,
            auto_contacts_supported,
            default_auto_contact_type,
            job_in_progress: false,
            contacts: Vec::new(),
            name_counter: 0,
            changed: false,
            auto_connectors: Vec::new(),
            deleted: false,
        }
    }

    /// Marks the collection deleted (its study was deleted, §5.1): every call
    /// fails with code 4 afterwards.
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the contact collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// The owner id of the study.
    #[must_use]
    pub const fn owner(&self) -> OwnerId {
        self.owner
    }

    /// The simulation model the contacts belong to.
    #[must_use]
    pub const fn model(&self) -> u32 {
        self.model
    }

    /// `noteJobInProgress`: the solve pipeline marks the study's jobs; while a
    /// job is in progress `autoGenerate` fails code 3 (§9.1).
    pub fn note_job_in_progress(&mut self, v: bool) {
        self.job_in_progress = v;
    }

    /// The change mark of §9.1 rule (5): true once an `autoGenerate` deleted
    /// or added a contact.
    #[must_use]
    pub const fn changed(&self) -> bool {
        self.changed
    }

    /// The pairs turned into automatic connectors by the last merge.
    #[must_use]
    pub fn auto_connectors(&self) -> &[(EntityRef, EntityRef)] {
        &self.auto_connectors
    }

    /// `item(index)`: the live contacts in the stored order; out of range
    /// fails code 3 (§9.1); code 4 for a deleted collection.
    pub fn item(&self, index: usize) -> Result<&Contact, SimError> {
        self.not_deleted()?;
        self.live()
            .get(index)
            .copied()
            .ok_or_else(|| bad_api("the index is out of range"))
    }

    /// `item(index)` mutably; code 4 for a deleted collection.
    pub fn item_mut(&mut self, index: usize) -> Result<&mut Contact, SimError> {
        self.not_deleted()?;
        let idx = self.live_index(index)?;
        Ok(&mut self.contacts[idx])
    }

    /// `itemByName(name)`: a null or empty name fails code 3; an unknown name
    /// returns null without an error (§9.1); code 4 for a deleted collection.
    pub fn item_by_name(&self, name: &str) -> Result<Option<&Contact>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name must not be empty"));
        }
        Ok(self.live().into_iter().find(|c| c.name() == name))
    }

    /// `count`: the number of live contacts (§9.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().len()
    }

    /// The live contacts in the stored order.
    pub fn items(&self) -> impl Iterator<Item = &Contact> + '_ {
        self.live().into_iter()
    }

    /// All stored contacts mutably (deleted ones included).
    pub fn items_mut(&mut self) -> &mut Vec<Contact> {
        &mut self.contacts
    }

    fn live(&self) -> Vec<&Contact> {
        self.contacts.iter().filter(|c| !c.deleted).collect()
    }

    fn live_index(&self, index: usize) -> Result<usize, SimError> {
        self.contacts
            .iter()
            .enumerate()
            .filter(|(_, c)| !c.deleted)
            .nth(index)
            .map(|(i, _)| i)
            .ok_or_else(|| bad_api("the index is out of range"))
    }

    // -- the §9.1 input factories ------------------------------------------------------

    /// `createBondedContactInput(isSymmetric, maxActivationDistance = null)`:
    /// an input of type `BondedContactType`. A null distance means automatic
    /// activation distance (§9.1).
    #[must_use]
    pub fn create_bonded_contact_input(
        &self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> ContactInput {
        ContactInput::new(
            ContactTypes::BondedContactType,
            is_symmetric,
            max_activation_distance,
            None,
        )
    }

    /// `createSeparationContactInput(isSymmetric, maxActivationDistance = null,
    /// coefficientOfStaticFriction = null)`: the friction coefficient only
    /// applies to Static Stress and Thermal Stress; null lets the solver
    /// choose (§9.1).
    #[must_use]
    pub fn create_separation_contact_input(
        &self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
        coefficient_of_static_friction: Option<f64>,
    ) -> ContactInput {
        ContactInput::new(
            ContactTypes::SeparationContactType,
            is_symmetric,
            max_activation_distance,
            coefficient_of_static_friction,
        )
    }

    /// `createSlidingContactInput(isSymmetric, maxActivationDistance = null)`:
    /// an input of type `SlidingContactType`.
    #[must_use]
    pub fn create_sliding_contact_input(
        &self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> ContactInput {
        ContactInput::new(
            ContactTypes::SlidingContactType,
            is_symmetric,
            max_activation_distance,
            None,
        )
    }

    /// `createRoughContactInput(isSymmetric, maxActivationDistance = null)`:
    /// an input of type `RoughContactType`.
    #[must_use]
    pub fn create_rough_contact_input(
        &self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> ContactInput {
        ContactInput::new(
            ContactTypes::RoughContactType,
            is_symmetric,
            max_activation_distance,
            None,
        )
    }

    /// `createOffsetBondedContactInput(isSymmetric, maxActivationDistance =
    /// null)`: an input of type `OffsetBondedContactType`. There is no factory
    /// for `FreeContactType` (§9.1).
    #[must_use]
    pub fn create_offset_bonded_contact_input(
        &self,
        is_symmetric: bool,
        max_activation_distance: Option<f64>,
    ) -> ContactInput {
        ContactInput::new(
            ContactTypes::OffsetBondedContactType,
            is_symmetric,
            max_activation_distance,
            None,
        )
    }

    // -- add (§9.1) ----------------------------------------------------------------------

    /// `add(input)`: returns the new manual `Contact`; on failure it fails
    /// code 3, and code 4 for a deleted collection. The rules (§9.1): both
    /// sets non-empty, each set faces of a single body, the two sets share no
    /// face, and the pair must not already belong to another contact.
    pub fn add(
        &mut self,
        input: &ContactInput,
        registry: &EntityRegistry,
    ) -> Result<Contact, SimError> {
        self.not_deleted()?;
        check_contact_entity_sets(&input.primary, &input.secondary, registry)?;
        if self.pair_exists(&input.primary, &input.secondary) {
            return Err(bad_api("the pair already belongs to another contact"));
        }
        let name = self.next_name();
        let contact = Contact::from_input(name, input, self.study_type);
        self.contacts.push(contact.clone());
        Ok(contact)
    }

    /// Whether a live contact already holds the same pair, in either order.
    fn pair_exists(&self, primary: &[EntityRef], secondary: &[EntityRef]) -> bool {
        self.contacts.iter().any(|c| {
            !c.deleted
                && ((same_set(c.primary_entities(), primary)
                    && same_set(c.secondary_entities(), secondary))
                    || (same_set(c.primary_entities(), secondary)
                        && same_set(c.secondary_entities(), primary)))
        })
    }

    fn next_name(&mut self) -> String {
        self.name_counter += 1;
        format!("Contact{}", self.name_counter)
    }

    // -- itemsByEntity (§9.1) -------------------------------------------------------------

    /// `itemsByEntity(entity1, entity2 = null)` (§9.1): each entity must be a
    /// body or a face — a body matches by body, a face matches only that exact
    /// face. With one entity it returns every contact that references the
    /// entity on either side; with two entities the contacts where one entity
    /// is on the primary side and the other on the secondary side, in either
    /// order. It returns an empty array when nothing matches, when `entity1`
    /// is null, or when either entity is of the wrong kind.
    pub fn items_by_entity(
        &self,
        entity1: Option<EntityRef>,
        entity2: Option<EntityRef>,
    ) -> Vec<Contact> {
        let e1 = match entity1 {
            Some(e) if matches!(e.kind, EntityKind::Body | EntityKind::Face) => e,
            _ => return Vec::new(),
        };
        match entity2 {
            None => self
                .contacts
                .iter()
                .filter(|c| !c.deleted && references(e1, c))
                .cloned()
                .collect(),
            Some(e2) => {
                if !matches!(e2.kind, EntityKind::Body | EntityKind::Face) {
                    return Vec::new();
                }
                self.contacts
                    .iter()
                    .filter(|c| !c.deleted && (on_sides(c, &e1, &e2) || on_sides(c, &e2, &e1)))
                    .cloned()
                    .collect()
            }
        }
    }

    // -- autoGenerate (§9.1) -----------------------------------------------------------------

    /// `autoGenerate()`: merges the job's result pairs into the study (§9.1):
    ///
    /// 1. solver-generated contacts are skipped — this collection never holds
    ///    them (they are the solver's internal `SimSolverContacts`);
    /// 2. every other existing contact is compared with the result: a contact
    ///    whose primary/secondary references equal a result pair, in either
    ///    order (the forward test runs first), consumes that pair and is kept
    ///    unchanged;
    /// 3. an existing contact with no matching pair is deleted unless it is
    ///    manual;
    /// 4. every remaining pair is added: pairs with the flag become automatic
    ///    connectors, the others become new contacts with the study's default
    ///    automatic contact type;
    /// 5. if anything was deleted or added, the change mark is set (rule (5):
    ///    the study's results go out of date, §5.2).
    ///
    /// Fails code 3 when the study type does not support automatic contacts or
    /// a job for the study is in progress. The returned bool is whether the
    /// merge changed the collection (port fixture: the spec gives no other
    /// meaning for the bool).
    pub fn auto_generate(
        &mut self,
        result: &[AutoContactPair],
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !self.auto_contacts_supported {
            return Err(bad_api(
                "the study type does not support automatic contacts",
            ));
        }
        if self.job_in_progress {
            return Err(bad_api("a job for the study is in progress"));
        }

        let mut remaining: Vec<AutoContactPair> = result.to_vec();
        let mut changed = false;

        // Rules (2) and (3): match every live contact against the remaining
        // pairs; consume each matched pair; delete unmatched non-manual
        // contacts.
        let mut stale: Vec<usize> = Vec::new();
        for (idx, contact) in self.contacts.iter().enumerate() {
            if contact.deleted {
                continue;
            }
            let mut matched = false;
            let mut i = 0;
            while i < remaining.len() {
                let pair = remaining[i];
                // The forward test runs first (§9.1), then the reversed one.
                let forward = contact.primary_entities().iter().any(|p| {
                    contact
                        .secondary_entities()
                        .iter()
                        .any(|s| *p == pair.primary && *s == pair.secondary)
                });
                let reverse = !forward
                    && contact.primary_entities().iter().any(|p| {
                        contact
                            .secondary_entities()
                            .iter()
                            .any(|s| *p == pair.secondary && *s == pair.primary)
                    });
                if forward || reverse {
                    matched = true;
                    remaining.remove(i);
                } else {
                    i += 1;
                }
            }
            if !matched && !contact.is_manual() {
                stale.push(idx);
            }
        }
        for &idx in stale.iter().rev() {
            self.contacts[idx].deleted = true;
            changed = true;
        }

        // Rule (4): every remaining pair is added.
        for pair in remaining {
            let (mut p, mut s) = (pair.primary, pair.secondary);
            if check_default_primary_secondary(p, s, registry) {
                std::mem::swap(&mut p, &mut s);
            }
            if pair.connector {
                self.auto_connectors.push((p, s));
            } else {
                let name = self.next_name();
                self.contacts.push(Contact::build(
                    name,
                    self.default_auto_contact_type,
                    vec![p],
                    vec![s],
                    false,
                    self.study_type,
                ));
            }
            changed = true;
        }

        // Rule (5): the change mark.
        if changed {
            self.changed = true;
        }
        Ok(changed)
    }
}

/// Whether a contact references an entity on either side (§9.1).
fn references(e: EntityRef, c: &Contact) -> bool {
    c.primary_entities()
        .iter()
        .chain(c.secondary_entities().iter())
        .any(|x| matches_ref(x, e))
}

/// Whether `a` is on the primary side and `b` on the secondary side (§9.1).
fn on_sides(c: &Contact, a: &EntityRef, b: &EntityRef) -> bool {
    c.primary_entities().iter().any(|x| matches_ref(x, *a))
        && c.secondary_entities().iter().any(|x| matches_ref(x, *b))
}

/// A body matches by body; a face matches only that exact face (§9.1).
fn matches_ref(x: &EntityRef, e: EntityRef) -> bool {
    match e.kind {
        EntityKind::Body => x.body == e.body,
        _ => *x == e,
    }
}

/// Whether two reference lists hold the same entities.
fn same_set(a: &[EntityRef], b: &[EntityRef]) -> bool {
    a.len() == b.len() && a.iter().all(|e| b.contains(e))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn owner() -> OwnerId {
        OwnerId(1)
    }

    /// A registry with two bodies, each holding one planar face — the two
    /// sides of a contact.
    fn fixture() -> (EntityRegistry, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let b1 = r.add_body();
        let f1 = r
            .add_face_with_surface(b1, crate::reference::FaceSurface::Planar)
            .unwrap();
        let b2 = r.add_body();
        let f2 = r
            .add_face_with_surface(b2, crate::reference::FaceSurface::Planar)
            .unwrap();
        (r, f1, f2)
    }

    fn lss_contacts() -> Contacts {
        Contacts::new(
            owner(),
            0,
            StudyTypes::LinearStaticStressStudyType,
            true,
            ContactTypes::BondedContactType,
        )
    }

    /// `item` out of range fails code 3; `itemByName` with an empty name fails
    /// code 3 and an unknown name returns null without an error (§9.1).
    #[test]
    fn queries() {
        let c = lss_contacts();
        assert!(c.item(0).is_err());
        assert_eq!(c.item(0).unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(
            c.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(c.item_by_name("Nope").unwrap().is_none());
        assert_eq!(c.count(), 0);
        assert!(c.items().next().is_none());
    }

    /// After the owning study is deleted (§5.1), every call on the collection
    /// fails with code 4: `set_deleted` makes `item`, `itemByName`, `add` and
    /// `autoGenerate` fail; the plain views stay readable.
    #[test]
    fn deleted_collection_fails_with_code_4() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        c.add(&input, &r).unwrap();
        assert_eq!(c.count(), 1);

        c.set_deleted();
        assert_eq!(
            c.item(0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            c.item_by_name("Contact1").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            c.add(&input, &r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            c.auto_generate(&[], &r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        // The plain views keep working; the stored contact is still there.
        assert_eq!(c.count(), 1);
        assert!(c.items().next().is_some());
    }

    /// The five factories set the type, the symmetry flag and the activation
    /// distance; a null distance means automatic (§9.1). There is no factory
    /// for `FreeContactType`.
    #[test]
    fn factories() {
        let c = lss_contacts();
        let bonded = c.create_bonded_contact_input(true, Some(0.5));
        assert_eq!(bonded.kind(), ContactTypes::BondedContactType);
        assert!(bonded.is_symmetric());
        assert!(!bonded.is_auto_max_activation_distance());
        assert_eq!(bonded.max_activation_distance(), Some(0.5));

        let sep = c.create_separation_contact_input(false, None, Some(0.4));
        assert_eq!(sep.kind(), ContactTypes::SeparationContactType);
        assert!(sep.is_auto_max_activation_distance());
        assert_eq!(sep.coefficient_of_static_friction(), Some(0.4));

        assert_eq!(
            c.create_sliding_contact_input(false, None).kind(),
            ContactTypes::SlidingContactType
        );
        assert_eq!(
            c.create_rough_contact_input(false, None).kind(),
            ContactTypes::RoughContactType
        );
        assert_eq!(
            c.create_offset_bonded_contact_input(true, None).kind(),
            ContactTypes::OffsetBondedContactType
        );
        // The friction is only on the separation factory; the others hold none.
        assert_eq!(
            c.create_bonded_contact_input(false, None)
                .coefficient_of_static_friction(),
            None
        );
    }

    /// `add` creates the manual contact with the running "Contact" name; the
    /// factory members and the advanced properties are copied; the input's
    /// entity setters enforce the one-side face rules (§9.1, §9.2).
    #[test]
    fn add_creates_manual_contact() {
        let (mut r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_separation_contact_input(true, Some(0.2), Some(0.35));
        input.set_max_radial_activation_distance(Some(1.0));
        assert!(input.set_primary_entities(vec![f1], &r).is_ok());
        assert!(input.set_secondary_entities(vec![f2], &r).is_ok());

        let contact = c.add(&input, &r).unwrap();
        assert_eq!(contact.name(), "Contact1");
        assert!(contact.is_manual());
        assert_eq!(contact.kind(), ContactTypes::SeparationContactType);
        assert!(contact.is_symmetric());
        assert_eq!(contact.max_activation_distance(), Some(0.2));
        assert!(!contact.is_auto_max_activation_distance());
        assert_eq!(contact.max_radial_activation_distance(), Some(1.0));
        assert_eq!(contact.primary_entities(), &[f1]);
        assert_eq!(contact.secondary_entities(), &[f2]);

        // The reversed pair is the same pair: the rule of `add` refuses it.
        let mut input_rev = c.create_bonded_contact_input(false, None);
        input_rev.set_primary_entities(vec![f2], &r).unwrap();
        input_rev.set_secondary_entities(vec![f1], &r).unwrap();
        assert_eq!(
            c.add(&input_rev, &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "the pair already belongs to another contact"
        );

        // A genuinely different pair gets the next running name.
        let b3 = r.add_body();
        let f3 = r
            .add_face_with_surface(b3, crate::reference::FaceSurface::Planar)
            .unwrap();
        let mut input2 = c.create_bonded_contact_input(false, None);
        input2.set_primary_entities(vec![f2], &r).unwrap();
        input2.set_secondary_entities(vec![f3], &r).unwrap();
        let second = c.add(&input2, &r).unwrap();
        assert_eq!(second.name(), "Contact2");
        assert_eq!(c.count(), 2);
    }

    /// The input's entity setters run the one-side face rules: empty, edges
    /// and faces from two bodies fail (§9.2 "the same face rules as add").
    #[test]
    fn input_entity_rules() {
        let (mut r, f1, f2) = fixture();
        let edge = r
            .add_edge_with_curve(f1.body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);

        assert!(
            input.set_primary_entities(vec![], &r).is_err(),
            "empty side"
        );
        assert!(input.set_primary_entities(vec![edge], &r).is_err(), "edge");
        let b3 = r.add_body();
        let f_other = r
            .add_face_with_surface(b3, crate::reference::FaceSurface::Planar)
            .unwrap();
        assert!(
            input.set_primary_entities(vec![f1, f_other], &r).is_err(),
            "two bodies on one side"
        );
        assert!(input.set_primary_entities(vec![f1], &r).is_ok());
        assert!(input.set_secondary_entities(vec![f2], &r).is_ok());
        assert_eq!(input.primary_entities(), &[f1]);
    }

    /// The `add` pair rules (§9.1): an edge side, a shared face and a pair
    /// that already belongs to another contact all fail code 3.
    #[test]
    fn add_pair_rules() {
        let (mut r, f1, f2) = fixture();
        let edge = r
            .add_edge_with_curve(f1.body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let mut c = lss_contacts();

        let mut input = c.create_bonded_contact_input(false, None);
        // Bypass the input setters' one-side check by building through the
        // factories and setting both sides valid, then test the pair rules.
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        assert!(c.add(&input, &r).is_ok());

        // The same pair again: it already belongs to another contact.
        let mut dup = c.create_bonded_contact_input(false, None);
        dup.set_primary_entities(vec![f1], &r).unwrap();
        dup.set_secondary_entities(vec![f2], &r).unwrap();
        assert_eq!(
            c.add(&dup, &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "the pair already belongs to another contact"
        );
        // The reversed pair is the same pair.
        let mut dup_rev = c.create_bonded_contact_input(false, None);
        dup_rev.set_primary_entities(vec![f2], &r).unwrap();
        dup_rev.set_secondary_entities(vec![f1], &r).unwrap();
        assert!(c.add(&dup_rev, &r).is_err());

        // A side that holds an edge fails (the input setter catches it first;
        // build the bad input by hand to prove the add rule itself).
        let mut bad = c.create_bonded_contact_input(false, None);
        bad.primary = vec![edge];
        bad.secondary = vec![f1];
        assert_eq!(
            c.add(&bad, &r).unwrap_err().code(),
            ErrorCode::BadApiCall,
            "an edge side fails at add"
        );

        // A shared face fails.
        let mut shared = c.create_bonded_contact_input(false, None);
        shared.primary = vec![f1];
        shared.secondary = vec![f1];
        assert!(c.add(&shared, &r).is_err(), "the two sets share a face");
    }

    /// `autoGenerate`: the unsupported study type and the job-in-progress
    /// state fail code 3 (§9.1).
    #[test]
    fn auto_generate_guards() {
        let (r, f1, f2) = fixture();
        let mut unsupported = Contacts::new(
            owner(),
            0,
            StudyTypes::ModalFrequenciesStudyType,
            false,
            ContactTypes::BondedContactType,
        );
        assert_eq!(
            unsupported
                .auto_generate(
                    &[AutoContactPair {
                        primary: f1,
                        secondary: f2,
                        connector: false
                    }],
                    &r
                )
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );

        let mut c = lss_contacts();
        c.note_job_in_progress(true);
        assert_eq!(
            c.auto_generate(
                &[AutoContactPair {
                    primary: f1,
                    secondary: f2,
                    connector: false
                }],
                &r
            )
            .unwrap_err()
            .code(),
            ErrorCode::BadApiCall
        );
        c.note_job_in_progress(false);
        assert!(
            c.auto_generate(
                &[AutoContactPair {
                    primary: f1,
                    secondary: f2,
                    connector: false
                }],
                &r
            )
            .is_ok()
        );
    }

    /// The §9.1 merge: a matching pair keeps the contact unchanged (its edited
    /// properties survive), an unmatched automatic contact is deleted, a manual
    /// contact survives, the remaining pairs become new contacts with the
    /// default type and `isManual == false`, and the change mark is set.
    #[test]
    fn auto_generate_merge() {
        let (mut r, f1, f2) = fixture();
        let b2 = r.add_body();
        let f3 = r
            .add_face_with_surface(b2, crate::reference::FaceSurface::Planar)
            .unwrap();
        let f4 = r
            .add_face_with_surface(b2, crate::reference::FaceSurface::Planar)
            .unwrap();
        let mut c = lss_contacts();

        // A manual contact with edited properties.
        let mut input = c.create_separation_contact_input(false, None, Some(0.4));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        c.add(&input, &r).unwrap();

        // An automatic contact (as a previous autoGenerate would have left).
        c.items_mut().push(Contact::build(
            "ContactAuto".to_string(),
            ContactTypes::BondedContactType,
            vec![f3],
            vec![f4],
            false,
            StudyTypes::LinearStaticStressStudyType,
        ));
        assert_eq!(c.count(), 2);

        let changed = c
            .auto_generate(
                &[
                    // Matches the manual contact in the reversed order.
                    AutoContactPair {
                        primary: f2,
                        secondary: f1,
                        connector: false,
                    },
                    // Matches the automatic contact forward.
                    AutoContactPair {
                        primary: f3,
                        secondary: f4,
                        connector: false,
                    },
                    // A new pair.
                    AutoContactPair {
                        primary: f1,
                        secondary: f3,
                        connector: false,
                    },
                ],
                &r,
            )
            .unwrap();
        assert!(changed, "something was added");
        assert!(c.changed(), "rule (5): the change mark is set");

        // The manual contact survived, unchanged (its edited friction reads
        // back; Static Stress applies the parameter).
        let manual = c.item_by_name("Contact1").unwrap().unwrap().clone();
        assert!(manual.is_manual());
        assert_eq!(manual.primary_entities(), &[f1]);
        assert_eq!(manual.coefficient_of_static_friction(), Some(0.4));
        // The automatic contact was kept (its pair matched).
        assert!(
            c.items()
                .any(|k| k.name() == "ContactAuto" && k.primary_entities() == [f3]),
            "the matched automatic contact is kept"
        );
        // The new pair became a new contact with the default type and
        // isManual == false.
        let new = c
            .items()
            .find(|k| k.primary_entities() == [f1] && k.secondary_entities() == [f3])
            .expect("the new pair was added");
        assert_eq!(
            new.kind(),
            ContactTypes::BondedContactType,
            "SimBonded default"
        );
        assert!(!new.is_manual());
    }

    /// Rule (3): an unmatched automatic contact is deleted; an unmatched
    /// manual contact survives (§9.1).
    #[test]
    fn auto_generate_deletes_stale() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();

        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        c.add(&input, &r).unwrap(); // manual "Contact1"

        c.items_mut().push(Contact::build(
            "Stale".to_string(),
            ContactTypes::BondedContactType,
            vec![f1],
            vec![f2],
            false,
            StudyTypes::LinearStaticStressStudyType,
        ));

        let changed = c
            .auto_generate(
                &[AutoContactPair {
                    primary: f1,
                    secondary: f2,
                    connector: false,
                }],
                &r,
            )
            .unwrap();
        assert!(changed, "the stale contact was deleted");
        assert_eq!(c.count(), 1, "only the manual contact is left");
        assert_eq!(c.item(0).unwrap().name(), "Contact1");
    }

    /// Rule (4): a pair with the flag becomes an automatic connector, not a
    /// contact (§9.1).
    #[test]
    fn auto_generate_connectors() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let changed = c
            .auto_generate(
                &[AutoContactPair {
                    primary: f1,
                    secondary: f2,
                    connector: true,
                }],
                &r,
            )
            .unwrap();
        assert!(changed);
        assert_eq!(c.count(), 0, "the flagged pair is not a contact");
        assert_eq!(c.auto_connectors(), [(f1, f2)].as_slice());
    }

    /// `itemsByEntity` (§9.1): a body matches by body, a face matches only
    /// that exact face; one entity matches either side; two entities must sit
    /// on opposite sides (either order); null or wrong-kind entities give an
    /// empty array.
    #[test]
    fn items_by_entity() {
        let (mut r, f1, f2) = fixture();
        let b1 = f1.body;
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        c.add(&input, &r).unwrap();

        // One entity: every contact referencing it on either side.
        assert_eq!(c.items_by_entity(Some(f1), None).len(), 1);
        assert_eq!(c.items_by_entity(Some(f2), None).len(), 1);
        // A body matches by body.
        assert_eq!(
            c.items_by_entity(Some(crate::reference::EntityRef::body(b1)), None)
                .len(),
            1
        );
        // A face not in the contact matches nothing.
        let b3 = r.add_body();
        let other = r
            .add_face_with_surface(b3, crate::reference::FaceSurface::Planar)
            .unwrap();
        assert!(c.items_by_entity(Some(other), None).is_empty());

        // Two entities on opposite sides, either order.
        assert_eq!(c.items_by_entity(Some(f1), Some(f2)).len(), 1);
        assert_eq!(c.items_by_entity(Some(f2), Some(f1)).len(), 1);
        // Both on the same side: nothing.
        assert!(c.items_by_entity(Some(f1), Some(f1)).is_empty());

        // Null entity1 or wrong kinds: empty.
        assert!(c.items_by_entity(None, None).is_empty());
        let edge = r
            .add_edge_with_curve(b1, crate::reference::EdgeCurve::Linear)
            .unwrap();
        assert!(c.items_by_entity(Some(edge), None).is_empty());
        assert!(c.items_by_entity(Some(f1), Some(edge)).is_empty());
    }

    /// `deleteMe` (§9.3): automatic contacts refuse deletion (false); manual
    /// contacts are deleted and the collection forgets them; every setter on
    /// the deleted contact fails code 4.
    #[test]
    fn delete_me() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        c.add(&input, &r).unwrap(); // manual "Contact1"

        // An automatic contact refuses deletion.
        c.items_mut().push(Contact::build(
            "Auto".to_string(),
            ContactTypes::BondedContactType,
            vec![f1],
            vec![f2],
            false,
            StudyTypes::LinearStaticStressStudyType,
        ));
        assert_eq!(c.count(), 2);
        assert!(!c.items_mut()[1].delete_me().unwrap());
        assert_eq!(c.count(), 2, "the automatic contact was not deleted");

        // The manual contact is deleted through the collection's own object.
        assert!(c.items_mut()[0].delete_me().unwrap());
        assert_eq!(c.count(), 1, "only the automatic contact is left");
        assert!(c.items().any(|k| k.name() == "Auto" && !k.is_manual()));

        // Every member of the deleted contact fails code 4.
        let mut detached = c.items_mut()[0].clone();
        assert_eq!(
            detached.set_name("X").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            detached.delete_me().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted,
            "a second deleteMe fails code 4"
        );
    }

    /// The type-changing setters (§9.3): each switches the type; a null
    /// activation distance turns the automatic distance back on; a negative
    /// value fails and changes nothing; a null friction clears the user value.
    #[test]
    fn type_setters() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(true, Some(0.3));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();
        assert_eq!(contact.kind(), ContactTypes::BondedContactType);
        assert!(!contact.is_auto_max_activation_distance());

        assert!(contact.set_to_separation(false, None, Some(0.5)).unwrap());
        assert_eq!(contact.kind(), ContactTypes::SeparationContactType);
        assert!(
            contact.is_auto_max_activation_distance(),
            "null turns auto on"
        );
        assert_eq!(contact.max_activation_distance(), None);
        assert_eq!(contact.coefficient_of_static_friction(), Some(0.5));

        // A null friction clears the user value.
        assert!(contact.set_to_separation(false, None, None).unwrap());
        assert_eq!(contact.coefficient_of_static_friction(), None);

        // A negative distance fails and changes nothing.
        let before = contact.kind();
        assert!(contact.set_to_rough(true, Some(-1.0)).is_err());
        assert_eq!(contact.kind(), before);
        assert!(contact.set_to_sliding(true, Some(-0.5)).is_err());
        assert!(contact.set_to_offset_bonded(true, Some(-0.1)).is_err());
        assert!(contact.set_to_bonded(false, Some(0.0)).unwrap());
        assert_eq!(contact.kind(), ContactTypes::BondedContactType);
        assert_eq!(contact.max_activation_distance(), Some(0.0));
        assert!(!contact.is_symmetric());
    }

    /// The parameter checks (§9.3, test `ContactsSet`): negative activation
    /// distances, friction, stiffness factor, maximum allowable penetration
    /// and stick stiffness fail and change nothing; a negative penetration
    /// surface offset is accepted; empty Optionals clear values.
    #[test]
    fn parameter_checks() {
        let (r, f1, f2) = fixture();
        let mut c = Contacts::new(
            owner(),
            0,
            StudyTypes::LinearStaticStressStudyType,
            true,
            ContactTypes::BondedContactType,
        );
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();

        // Negative activation distances of setActivationDistances.
        assert!(
            contact
                .set_activation_distances(Some(1.0), Some(2.0))
                .is_ok()
        );
        assert_eq!(contact.max_radial_activation_distance(), Some(1.0));
        assert!(contact.set_activation_distances(Some(-1.0), None).is_err());
        assert_eq!(
            contact.max_radial_activation_distance(),
            Some(1.0),
            "the failed call changed nothing"
        );
        assert!(contact.set_activation_distances(None, Some(-2.0)).is_err());
        // Null clears.
        assert!(contact.set_activation_distances(None, None).unwrap());
        assert_eq!(contact.max_radial_activation_distance(), None);
        assert_eq!(contact.max_normal_activation_distance(), None);

        // setContactStiffness: negative stiffness/penetration-limit/stick fail.
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.5, Some(0.1), Some(0.2))
                .is_ok()
        );
        assert_eq!(contact.stiffness_factor(), Some(1.0));
        assert_eq!(contact.penetration_surface_offset(), Some(0.5));
        assert_eq!(contact.max_allowable_penetration(), Some(0.1));
        assert_eq!(contact.frictional_stiffness_for_stick(), Some(0.2));

        assert!(
            contact
                .set_contact_stiffness(-1.0, 0.0, None, None)
                .is_err()
        );
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.0, Some(-0.1), None)
                .is_err()
        );
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.0, None, Some(-0.1))
                .is_err()
        );
        assert_eq!(contact.stiffness_factor(), Some(1.0), "unchanged");

        // A negative penetration surface offset is accepted (§9.3).
        assert!(
            contact
                .set_contact_stiffness(1.0, -1.0, None, None)
                .unwrap()
        );
        assert_eq!(contact.penetration_surface_offset(), Some(-1.0));

        // Empty Optionals clear the two optional parameters.
        assert!(contact.set_contact_stiffness(2.0, 0.5, None, None).is_ok());
        assert_eq!(contact.max_allowable_penetration(), None);
        assert_eq!(contact.frictional_stiffness_for_stick(), None);
    }

    /// The study-type restrictions (§9.3): parameters that do not apply read
    /// as null and setting them has no effect; `setThermalConductance` returns
    /// true but has no effect outside Thermal studies.
    #[test]
    fn study_type_gating() {
        let (r, f1, f2) = fixture();

        // A Static Stress study: thermal conductance has no effect and reads
        // null; the maximum allowable penetration applies; the stick stiffness
        // applies; the friction applies.
        let mut c = Contacts::new(
            owner(),
            0,
            StudyTypes::LinearStaticStressStudyType,
            true,
            ContactTypes::BondedContactType,
        );
        let mut input = c.create_separation_contact_input(false, None, Some(0.3));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();

        assert!(contact.set_thermal_conductance(Some(50.0)).unwrap(), "true");
        assert_eq!(
            contact.thermal_conductance(),
            None,
            "no effect on a Static Stress study"
        );
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.0, Some(0.2), Some(0.3))
                .is_ok()
        );
        assert_eq!(contact.max_allowable_penetration(), Some(0.2));
        assert_eq!(contact.frictional_stiffness_for_stick(), Some(0.3));
        assert_eq!(contact.coefficient_of_static_friction(), Some(0.3));

        // A Thermal study: the stick stiffness reads null and its setter has
        // no effect; the penetration limit reads null; the friction reads
        // null; the thermal conductance applies.
        let mut thermal = Contacts::new(
            owner(),
            0,
            StudyTypes::ThermalStudyType,
            true,
            ContactTypes::BondedContactType,
        );
        let mut input = thermal.create_separation_contact_input(false, None, Some(0.3));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = thermal.add(&input, &r).unwrap();
        assert!(contact.set_thermal_conductance(Some(75.0)).unwrap());
        assert_eq!(contact.thermal_conductance(), Some(75.0));
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.0, Some(0.2), Some(0.9))
                .is_ok()
        );
        assert_eq!(
            contact.max_allowable_penetration(),
            None,
            "not a Static Stress / Thermal Stress study"
        );
        assert_eq!(
            contact.frictional_stiffness_for_stick(),
            None,
            "ignored on Thermal"
        );
        assert_eq!(
            contact.coefficient_of_static_friction(),
            None,
            "not Static Stress / Thermal Stress"
        );

        // A Thermal Stress study: everything applies.
        let mut stress = Contacts::new(
            owner(),
            0,
            StudyTypes::ThermalStressStudyType,
            true,
            ContactTypes::BondedContactType,
        );
        let mut input = stress.create_separation_contact_input(false, None, Some(0.3));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = stress.add(&input, &r).unwrap();
        assert!(contact.set_thermal_conductance(Some(10.0)).unwrap());
        assert_eq!(contact.thermal_conductance(), Some(10.0));
        assert!(
            contact
                .set_contact_stiffness(1.0, 0.0, Some(0.2), Some(0.4))
                .is_ok()
        );
        assert_eq!(contact.max_allowable_penetration(), Some(0.2));
        assert_eq!(contact.frictional_stiffness_for_stick(), Some(0.4));
        assert_eq!(contact.coefficient_of_static_friction(), Some(0.3));
    }

    /// The event-simulation gate (§9.3): dynamic and quasi-static studies
    /// report `UnknownStudyType` and every setter fails code 3 while the base
    /// reads work.
    #[test]
    fn event_study_setters_refused() {
        let (r, f1, f2) = fixture();
        let mut c = Contacts::new(
            owner(),
            0,
            StudyTypes::UnknownStudyType,
            true,
            ContactTypes::BondedContactType,
        );
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();

        // The base reads work.
        assert_eq!(contact.name(), "Contact1");
        assert_eq!(contact.kind(), ContactTypes::BondedContactType);
        assert!(!contact.is_symmetric(), "the factory flag reads back");
        assert_eq!(contact.max_activation_distance(), None);

        // Every setter fails code 3 (test ContactsSet: the five setTo* and
        // the three parameter setters).
        assert_eq!(
            contact.set_to_bonded(false, None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_to_separation(false, None, None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact.set_to_sliding(false, None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact.set_to_rough(false, None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_to_offset_bonded(false, None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_activation_distances(Some(1.0), None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_contact_stiffness(1.0, 0.0, None, None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_thermal_conductance(Some(1.0))
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact
                .set_entities(vec![f2], vec![f1], &r)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact.set_name("X").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            contact.set_is_suppressed(true).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// `setEntities` (§9.3, test `ContactsEditEntities`): manual contacts
    /// only; bodies, edges, mixed lists, the same faces on both sides and an
    /// empty side fail and keep the old entities; the type and the parameters
    /// are kept.
    #[test]
    fn set_entities_rules() {
        let (mut r, f1, f2) = fixture();
        let f3 = r
            .add_face_with_surface(f1.body, crate::reference::FaceSurface::Planar)
            .unwrap();
        let edge = r
            .add_edge_with_curve(f1.body, crate::reference::EdgeCurve::Linear)
            .unwrap();
        let mut c = lss_contacts();
        let mut input = c.create_separation_contact_input(false, None, Some(0.3));
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();

        // Automatic contacts refuse the edit (false).
        let mut auto = Contact::build(
            "Auto".to_string(),
            ContactTypes::BondedContactType,
            vec![f1],
            vec![f2],
            false,
            StudyTypes::LinearStaticStressStudyType,
        );
        assert!(!auto.set_entities(vec![f2], vec![f1], &r).unwrap());

        // The failed edits keep the old entities.
        assert!(
            contact.set_entities(vec![f1], vec![], &r).is_err(),
            "empty side"
        );
        assert!(
            contact.set_entities(vec![edge], vec![f2], &r).is_err(),
            "edge"
        );
        assert!(
            contact.set_entities(vec![f1, f2], vec![f3], &r).is_err(),
            "two bodies on one side"
        );
        assert!(
            contact
                .set_entities(
                    vec![crate::reference::EntityRef::body(f1.body)],
                    vec![f2],
                    &r
                )
                .is_err(),
            "bodies are not contact entities"
        );
        assert!(
            contact.set_entities(vec![f1], vec![f1], &r).is_err(),
            "the same face on both sides"
        );
        assert_eq!(
            contact.primary_entities(),
            &[f1],
            "the old entities are kept"
        );
        assert_eq!(contact.secondary_entities(), &[f2]);

        // The successful edit keeps the type and the parameters.
        assert!(contact.set_entities(vec![f3], vec![f2], &r).unwrap());
        assert_eq!(contact.primary_entities(), &[f3]);
        assert_eq!(contact.kind(), ContactTypes::SeparationContactType);
        assert_eq!(contact.coefficient_of_static_friction(), Some(0.3));
    }

    /// `name("")` fails (§9.3).
    #[test]
    fn name_rules() {
        let (r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();
        assert_eq!(
            contact.set_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(contact.set_name("Glued").unwrap());
        assert_eq!(contact.name(), "Glued");
    }

    /// The health re-resolution (§9.3): suppressed -> Excluded; one lost side
    /// -> LostReference; every reference lost -> Invalid.
    #[test]
    fn health_status() {
        let (mut r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();
        assert_eq!(
            contact.health_status(&r),
            HealthStatuses::UpToDateHealthStatus
        );

        assert!(contact.set_is_suppressed(true).unwrap());
        assert_eq!(
            contact.health_status(&r),
            HealthStatuses::ExcludedHealthStatus
        );
        assert!(contact.set_is_suppressed(false).unwrap());

        // One side's body is deleted: the union has a lost reference.
        r.remove_body(f1.body);
        assert_eq!(
            contact.health_status(&r),
            HealthStatuses::LostReferenceHealthStatus
        );
        // Both sides lost: every reference is lost -> Invalid.
        r.remove_body(f2.body);
        assert_eq!(
            contact.health_status(&r),
            HealthStatuses::InvalidHealthStatus
        );
    }

    /// `isolate` / `unisolate` (§9.3): isolate hides every body the contact
    /// does not reference and only the most recent call is reflected;
    /// unisolate restores and acts on the shared document state.
    #[test]
    fn isolate_unisolate() {
        let (mut r, f1, f2) = fixture();
        let mut c = lss_contacts();
        let mut input = c.create_bonded_contact_input(false, None);
        input.set_primary_entities(vec![f1], &r).unwrap();
        input.set_secondary_entities(vec![f2], &r).unwrap();
        let mut contact = c.add(&input, &r).unwrap();

        let mut state = IsolationState::new();
        assert!(state.is_empty());
        assert!(contact.isolate(&mut state, &r).unwrap());
        let b1 = f1.body;
        let b2 = f2.body;
        assert!(!state.is_hidden(b1));
        assert!(!state.is_hidden(b2));
        // A third body with a face exists in the registry: it is hidden.
        let b3 = r.add_body();
        let f5 = r
            .add_face_with_surface(b3, crate::reference::FaceSurface::Planar)
            .unwrap();
        assert!(contact.isolate(&mut state, &r).unwrap());
        assert!(state.is_hidden(b3), "the unreferenced body is hidden");
        // Only the most recent isolate is reflected: a second contact that
        // references the third body replaces the hidden set.
        let mut input2 = c.create_bonded_contact_input(false, None);
        input2.set_primary_entities(vec![f1], &r).unwrap();
        input2.set_secondary_entities(vec![f5], &r).unwrap();
        let mut second = c.add(&input2, &r).unwrap();
        assert!(second.isolate(&mut state, &r).unwrap());
        assert!(!state.is_hidden(b3), "the previous isolation is replaced");
        assert!(state.is_hidden(b2), "the new isolation hides the old body");

        // unisolate restores; calling it with nothing isolated is a no-op
        // success (§9.3).
        assert!(contact.unisolate(&mut state).unwrap());
        assert!(state.is_empty());
        assert!(contact.unisolate(&mut state).unwrap());
        assert!(state.is_empty());
    }

    /// A generated edge-to-face pair involving a sheet body is stored face first;
    /// solid-only pairs keep the reported order.
    #[test]
    fn auto_pair_order() {
        let mut reg = EntityRegistry::new();
        let solid = reg.add_body_in_model(0);
        let sheet = reg.add_body_in_model(0);
        reg.mark_body_sheet(sheet);
        let edge = reg.add_entity(sheet, EntityKind::Edge).unwrap();
        let face = reg.add_entity(solid, EntityKind::Face).unwrap();
        assert!(check_default_primary_secondary(edge, face, &reg));
        assert!(!check_default_primary_secondary(face, edge, &reg));
        let solid2 = reg.add_body_in_model(0);
        let solid_edge = reg.add_entity(solid2, EntityKind::Edge).unwrap();
        assert!(!check_default_primary_secondary(solid_edge, face, &reg));
    }
}
