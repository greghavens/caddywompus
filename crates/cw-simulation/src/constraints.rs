//! Constraints (§7): the per-load-case `Constraints` collection, the
//! `ConstraintInput` factories, the created `Constraint` objects and their edit
//! rules.
//!
//! Validation happens at [`Constraints::add`], in the order the shared
//! constraint-creation helper runs it (§7.1): every entity must belong to this
//! simulation model; at least one entity must be valid geometry for the kind;
//! solid bodies are refused; a kind the API cannot build fails with code 5; a
//! deleted entity fails with code 4; a final input validation can fail. The
//! `create*Input` factories themselves run no entity checks.
//!
//! A pin input with several entities creates one pin per entity (one undo step)
//! and `add` returns the pin of the **last** entity; every other kind, or a pin
//! with one selection, creates one constraint holding all selections.

use cw_math::Vector3;

use crate::enums::ConstraintTypes;
use crate::error::{ErrorCode, NOT_IMPLEMENTED_MESSAGE, SimError};
use crate::reference::{
    EdgeCurve, EntityKind, EntityRef, EntityRegistry, FaceSurface, object_health,
};
use crate::values::AxisMaskDefinition;

/// The identity stamp a constraint input carries: an input created for a different
/// load case fails with code 3 at `add` (§7.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct OwnerId(pub u64);

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// A constraint input (§7.2): the kind, the entities and the four structural
/// properties.
///
/// None of the input setters checks the input's constraint type; the properties
/// that do not apply to the kind are accepted and stored and `add` ignores them.
/// A null mask means all axes fixed at creation time (the factory tables of
/// §7.1); `remotePosition` never set gives the origin (0, 0, 0) in cm.
#[derive(Debug, Clone, PartialEq)]
pub struct ConstraintInput {
    kind: ConstraintTypes,
    entities: Vec<EntityRef>,
    constrained_translations: Option<AxisMaskDefinition>,
    constrained_rotations: Option<AxisMaskDefinition>,
    displacement: Option<Vector3>,
    remote_position: Option<Vector3>,
    /// `Setting remotePosition also marks the position as set` (§7.2).
    remote_position_set: bool,
    owner: OwnerId,
}

impl ConstraintInput {
    /// `type`: the kind set by the factory that created the input.
    #[must_use]
    pub const fn kind(&self) -> ConstraintTypes {
        self.kind
    }

    /// `entities`: the referenced geometry.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` get/set; the input setters run no checks (§7.2).
    pub fn set_entities(&mut self, entities: Vec<EntityRef>) {
        self.entities = entities;
    }

    /// `constrainedTranslations`: null returns false **without** raising or
    /// setting an error; otherwise the three flags are stored and true is
    /// returned. No all-false check is done on the input.
    pub fn set_constrained_translations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        match mask {
            None => Ok(false),
            Some(m) => {
                self.constrained_translations = Some(m);
                Ok(true)
            }
        }
    }

    /// `constrainedRotations`: the same null rule as translations.
    pub fn set_constrained_rotations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        match mask {
            None => Ok(false),
            Some(m) => {
                self.constrained_rotations = Some(m);
                Ok(true)
            }
        }
    }

    /// `constrainedTranslations` snapshot, or `None` when never set.
    #[must_use]
    pub const fn translations(&self) -> Option<AxisMaskDefinition> {
        self.constrained_translations
    }

    /// `constrainedRotations` snapshot, or `None` when never set.
    #[must_use]
    pub const fn rotations(&self) -> Option<AxisMaskDefinition> {
        self.constrained_rotations
    }

    /// `displacement` (cm): null fails with code 3; finiteness is **not**
    /// checked — NaN and infinite components are stored.
    pub fn set_displacement(&mut self, v: Option<Vector3>) -> Result<bool, SimError> {
        match v {
            None => Err(bad_api("displacement is null")),
            Some(v) => {
                self.displacement = Some(v);
                Ok(true)
            }
        }
    }

    /// `displacement` snapshot, or `None` when never set.
    #[must_use]
    pub const fn displacement(&self) -> Option<Vector3> {
        self.displacement
    }

    /// `remotePosition` (cm): null fails with code 3; finiteness is not checked;
    /// setting it also marks the position as set.
    pub fn set_remote_position(&mut self, v: Option<Vector3>) -> Result<bool, SimError> {
        match v {
            None => Err(bad_api("remotePosition is null")),
            Some(v) => {
                self.remote_position = Some(v);
                self.remote_position_set = true;
                Ok(true)
            }
        }
    }

    /// `remotePosition` snapshot, or `None` when never set.
    #[must_use]
    pub const fn remote_position(&self) -> Option<Vector3> {
        self.remote_position
    }

    /// Whether `remotePosition` was set (§7.2's set marker).
    #[must_use]
    pub const fn remote_position_set(&self) -> bool {
        self.remote_position_set
    }

    /// The owner collection stamp (binding-internal).
    #[must_use]
    pub const fn owner(&self) -> OwnerId {
        self.owner
    }
}

/// A created constraint (§7.3).
///
/// Constraints are simulation-product objects: they reference design B-Rep
/// through entity-tracking references and are not design-timeline features. When
/// a referenced face changes or disappears, `healthStatus` becomes
/// `LostReferenceHealthStatus` (some references lost) or `InvalidHealthStatus`
/// (all lost); a suppressed constraint reports `ExcludedHealthStatus`.
#[derive(Debug, Clone, PartialEq)]
pub struct Constraint {
    pub(crate) name: String,
    pub(crate) kind: ConstraintTypes,
    pub(crate) entities: Vec<EntityRef>,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
    pub(crate) constrained_translations: AxisMaskDefinition,
    pub(crate) constrained_rotations: AxisMaskDefinition,
    pub(crate) displacement: Vector3,
    pub(crate) remote_position: Vector3,
}

impl Constraint {
    /// The constraint kind.
    #[must_use]
    pub const fn kind(&self) -> ConstraintTypes {
        self.kind
    }

    /// `name`: renames are read back verbatim (no collision handling on a
    /// constraint rename).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `name`: an empty name fails with code 3.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the constraint name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `entities` with the creation rules (§7.3): whole bodies are never valid,
    /// mixing kinds is never valid.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set: empty, null-containing, mixed-kind and foreign-model lists
    /// fail and keep the previous entities.
    pub fn set_entities(
        &mut self,
        entities: Vec<EntityRef>,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if entities.is_empty() {
            return Err(bad_api("the entity list is empty"));
        }
        let first_kind = entities[0].kind;
        for e in &entities {
            if e.kind != first_kind {
                return Err(bad_api("the entity list mixes entity kinds"));
            }
            if e.kind == EntityKind::Body {
                return Err(bad_api("whole bodies are never valid constraint entities"));
            }
            if registry.model_of(e.body) != Some(model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        self.entities = entities;
        Ok(true)
    }

    /// `isSuppressed`: a suppressed constraint is left out of solving and reports
    /// `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; returns false if suppression is unsupported (no
    /// constraint kind is documented as unsupported, so the port returns true).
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

    /// `constrainedTranslations` (cylindrical axes for a pin).
    #[must_use]
    pub const fn constrained_translations(&self) -> AxisMaskDefinition {
        self.constrained_translations
    }

    /// `constrainedTranslations` set: null fails with code 3; for Fixed, Pin and
    /// PrescribedDisplacement an all-false mask fails and keeps the old mask;
    /// for Remote all-false is allowed while the combined rule still holds.
    pub fn set_constrained_translations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(mask) = mask else {
            return Err(bad_api("the translation mask is null"));
        };
        match self.kind {
            ConstraintTypes::FixedConstraintType
            | ConstraintTypes::PinConstraintType
            | ConstraintTypes::PrescribedDisplacementConstraintType
                if !mask.any() =>
            {
                return Err(bad_api("at least one axis must be constrained"));
            }
            ConstraintTypes::RemoteConstraintType
                if !mask.any() && !self.constrained_rotations.any() =>
            {
                return Err(bad_api(
                    "a remote constraint must constrain at least one direction across its two masks",
                ));
            }
            _ => {}
        }
        self.constrained_translations = mask;
        Ok(true)
    }

    /// `constrainedRotations` (Remote only).
    #[must_use]
    pub const fn constrained_rotations(&self) -> AxisMaskDefinition {
        self.constrained_rotations
    }

    /// `constrainedRotations` set: null fails with code 3; a rotations mask that
    /// would leave no direction constrained in either mask fails.
    pub fn set_constrained_rotations(
        &mut self,
        mask: Option<AxisMaskDefinition>,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(mask) = mask else {
            return Err(bad_api("the rotation mask is null"));
        };
        if !mask.any() && !self.constrained_translations.any() {
            return Err(bad_api(
                "a remote constraint must constrain at least one direction across its two masks",
            ));
        }
        self.constrained_rotations = mask;
        Ok(true)
    }

    /// `displacement` (cm). The solver only uses displacement components whose
    /// axis is constrained; the others are kept but ignored.
    #[must_use]
    pub const fn displacement(&self) -> Vector3 {
        self.displacement
    }

    /// `displacement` set: null fails with code 3 and non-finite components fail
    /// with code 3, both keeping the old value.
    pub fn set_displacement(&mut self, v: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
            return Err(bad_api("the displacement has a non-finite component"));
        }
        self.displacement = v;
        Ok(true)
    }

    /// `remotePosition` (cm).
    #[must_use]
    pub const fn remote_position(&self) -> Vector3 {
        self.remote_position
    }

    /// `remotePosition` set: null fails with code 3 and non-finite components
    /// fail with code 3, both keeping the old value.
    pub fn set_remote_position(&mut self, v: Vector3) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
            return Err(bad_api("the remote position has a non-finite component"));
        }
        self.remote_position = v;
        Ok(true)
    }

    /// `deleteMe()`: removes the constraint. A deleted constraint's `deleteMe()`
    /// fails (the object is gone), like every other member on it.
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.deleted = true;
        Ok(true)
    }

    /// `isValid`-style guard: every member of a deleted constraint fails with
    /// code 4 (§5.1 `DeleteStudy`: any call on a deleted object or its children
    /// fails with code 4).
    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the constraint has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// `healthStatus`: `ExcludedHealthStatus` while suppressed, otherwise the
    /// re-resolution rule over the entity references.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> crate::enums::HealthStatuses {
        object_health(&self.entities, registry, self.suppressed)
    }

    /// Whether the API object is still alive.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    fn new(
        kind: ConstraintTypes,
        entities: Vec<EntityRef>,
        translations: AxisMaskDefinition,
        rotations: AxisMaskDefinition,
        displacement: Vector3,
        remote_position: Vector3,
    ) -> Self {
        Self {
            name: String::new(),
            kind,
            entities,
            suppressed: false,
            visible: true,
            deleted: false,
            constrained_translations: translations,
            constrained_rotations: rotations,
            displacement,
            remote_position,
        }
    }
}

/// All-false mask; used where a kind does not use an axis group.
const NO_AXES: AxisMaskDefinition = AxisMaskDefinition::create(false, false, false);

/// The per-kind builder defaults (§7.2): a null mask means all fixed, a null
/// displacement means zero, a null remote position means the origin.
const ALL_AXES: AxisMaskDefinition = AxisMaskDefinition::create(true, true, true);

/// Builds the constraint(s) an input creates, copying only what the kind uses
/// (the per-kind request builder of §7.2).
fn build_constraints(kind: ConstraintTypes, input: &ConstraintInput) -> Vec<Constraint> {
    let entities = input.entities.clone();
    let translations = input.translations().unwrap_or(ALL_AXES);
    match kind {
        ConstraintTypes::FixedConstraintType => {
            vec![Constraint::new(
                kind,
                entities,
                translations,
                NO_AXES,
                Vector3::default(),
                Vector3::default(),
            )]
        }
        // Cylindrical axes: X radial, Y axial, Z tangential.
        ConstraintTypes::PinConstraintType => {
            if entities.len() >= 2 {
                // One pin per entity, all in the same transaction; the request
                // walks the selections in order and each run overwrites the
                // result, so `add` returns the pin of the last entity.
                entities
                    .iter()
                    .map(|e| {
                        Constraint::new(
                            kind,
                            vec![*e],
                            translations,
                            NO_AXES,
                            Vector3::default(),
                            Vector3::default(),
                        )
                    })
                    .collect()
            } else {
                vec![Constraint::new(
                    kind,
                    entities,
                    translations,
                    NO_AXES,
                    Vector3::default(),
                    Vector3::default(),
                )]
            }
        }
        ConstraintTypes::PrescribedDisplacementConstraintType => {
            // The prescribed-displacement builder copies the six displacement
            // components (translations, then rotations).
            vec![Constraint::new(
                kind,
                entities,
                translations,
                NO_AXES,
                input.displacement().unwrap_or_default(),
                Vector3::default(),
            )]
        }
        ConstraintTypes::FrictionlessConstraintType => {
            vec![Constraint::new(
                kind,
                entities,
                NO_AXES,
                NO_AXES,
                Vector3::default(),
                Vector3::default(),
            )]
        }
        ConstraintTypes::RemoteConstraintType => {
            // The remote builder also copies the displacement components and
            // the remote position; a position never set gets the origin.
            vec![Constraint::new(
                kind,
                entities,
                translations,
                input.rotations().unwrap_or(ALL_AXES),
                input.displacement().unwrap_or_default(),
                input.remote_position().unwrap_or_default(),
            )]
        }
        _ => Vec::new(),
    }
}

/// Whether an entity is valid geometry for the constraint kind (§7.1 step 2):
/// whole bodies are never valid, mixing kinds is never valid, and the
/// surface-restricted kinds accept only their surfaces.
fn entity_valid_for_kind(
    kind: ConstraintTypes,
    entities: &[EntityRef],
    registry: &EntityRegistry,
) -> bool {
    let Some(first) = entities.first().map(|e| e.kind) else {
        return false;
    };
    if !entities.iter().all(|e| e.kind == first) {
        return false;
    }
    entities.iter().all(|e| {
        let sheet = registry.is_sheet_body(e.body);
        match kind {
            // Faces, edges or vertices of any subtype.
            ConstraintTypes::FixedConstraintType
            | ConstraintTypes::PrescribedDisplacementConstraintType => matches!(
                e.kind,
                EntityKind::Face | EntityKind::Edge | EntityKind::Vertex
            ),
            // Faces only.
            ConstraintTypes::RemoteConstraintType => e.kind == EntityKind::Face,
            // Cylindrical faces, or circular edges of sheet bodies.
            ConstraintTypes::PinConstraintType => match e.kind {
                EntityKind::Face => registry.surface_of(e) == Some(FaceSurface::Cylindrical),
                EntityKind::Edge => sheet && registry.curve_of(e) == Some(EdgeCurve::Circular),
                _ => false,
            },
            // Planar, cylindrical or spherical faces, or straight or planar edges
            // of sheet bodies.
            ConstraintTypes::FrictionlessConstraintType => match e.kind {
                EntityKind::Face => matches!(
                    registry.surface_of(e),
                    Some(FaceSurface::Planar | FaceSurface::Cylindrical | FaceSurface::Spherical)
                ),
                EntityKind::Edge => {
                    sheet
                        && matches!(
                            registry.curve_of(e),
                            Some(EdgeCurve::Linear | EdgeCurve::Circular | EdgeCurve::Planar)
                        )
                }
                _ => false,
            },
            _ => false,
        }
    })
}

/// The per-load-case `Constraints` collection (§7.1).
#[derive(Debug, Clone, PartialEq)]
pub struct Constraints {
    pub(crate) owner: OwnerId,
    /// The simulation model every entity must belong to.
    pub(crate) model: u32,
    pub(crate) items: Vec<Constraint>,
    /// Collection visibility: hiding it hides all constraints; showing it
    /// restores each constraint's own flag.
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
}

impl Constraints {
    /// A collection over a load case's model; `owner` stamps the inputs the
    /// factories create.
    #[must_use]
    pub const fn new(owner: OwnerId, model: u32) -> Self {
        Self {
            owner,
            model,
            items: Vec::new(),
            visible: true,
            deleted: false,
        }
    }

    /// `item(index)`: out of range fails with code 3.
    pub fn item(&self, index: usize) -> Result<&Constraint, SimError> {
        self.not_deleted()?;
        self.items.get(index).ok_or_else(|| {
            bad_api(format!(
                "index {index} is out of the range 0..{}",
                self.items.len()
            ))
        })
    }

    /// `itemByName(name)`: null without an error when nothing matches; an empty
    /// name fails with code 3 (the shared name rule of §1.2).
    pub fn item_by_name(&self, name: &str) -> Result<Option<&Constraint>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(self.items.iter().find(|c| c.name() == name))
    }

    /// `count`: the number of constraints.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// The stored constraints (the collection's own list).
    #[must_use]
    pub fn items(&self) -> &[Constraint] {
        &self.items
    }

    /// The stored constraints, mutably (test and edit access).
    pub fn items_mut(&mut self) -> &mut [Constraint] {
        &mut self.items
    }

    /// `isVisible`: collection visibility.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// Hiding it hides all constraints; showing it restores each constraint's
    /// own flag.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the constraint collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// Empties the collection (its load case re-initialised after the last load
    /// case was deleted, §5.3).
    pub fn clear(&mut self) {
        self.items.clear();
    }

    /// Marks the collection deleted: every member fails with code 4 afterwards
    /// (§5.1: any call on a deleted study's children fails with code 4).
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    /// `createFixedConstraintInput(entities, constrainedTranslations = null)`:
    /// entities may be faces, edges or vertices of any subtype; a null mask
    /// means X, Y and Z all fixed.
    #[must_use]
    pub fn create_fixed_constraint_input(
        &self,
        entities: Vec<EntityRef>,
        constrained_translations: Option<AxisMaskDefinition>,
    ) -> ConstraintInput {
        ConstraintInput {
            kind: ConstraintTypes::FixedConstraintType,
            entities,
            constrained_translations,
            constrained_rotations: None,
            displacement: None,
            remote_position: None,
            remote_position_set: false,
            owner: self.owner,
        }
    }

    /// `createPinConstraintInput(entities, constrainedTranslations = null)`:
    /// entities must be cylindrical faces; the mask is in cylindrical axes
    /// (X radial, Y axial, Z tangential); null means all three. `add()` creates
    /// one PinConstraint per entity.
    #[must_use]
    pub fn create_pin_constraint_input(
        &self,
        entities: Vec<EntityRef>,
        constrained_translations: Option<AxisMaskDefinition>,
    ) -> ConstraintInput {
        ConstraintInput {
            kind: ConstraintTypes::PinConstraintType,
            entities,
            constrained_translations,
            constrained_rotations: None,
            displacement: None,
            remote_position: None,
            remote_position_set: false,
            owner: self.owner,
        }
    }

    /// `createPrescribedDisplacementConstraintInput(entities,
    /// constrainedTranslations = null, displacement = null)`: entities may be
    /// faces, edges or vertices; a null mask means all three; a null
    /// `Vector3D` means a zero displacement; displacement is in cm.
    #[must_use]
    pub fn create_prescribed_displacement_constraint_input(
        &self,
        entities: Vec<EntityRef>,
        constrained_translations: Option<AxisMaskDefinition>,
        displacement: Option<Vector3>,
    ) -> ConstraintInput {
        ConstraintInput {
            kind: ConstraintTypes::PrescribedDisplacementConstraintType,
            entities,
            constrained_translations,
            constrained_rotations: None,
            displacement,
            remote_position: None,
            remote_position_set: false,
            owner: self.owner,
        }
    }

    /// `createFrictionlessConstraintInput(entities)`: entities must be planar,
    /// cylindrical or spherical faces.
    #[must_use]
    pub fn create_frictionless_constraint_input(
        &self,
        entities: Vec<EntityRef>,
    ) -> ConstraintInput {
        ConstraintInput {
            kind: ConstraintTypes::FrictionlessConstraintType,
            entities,
            constrained_translations: None,
            constrained_rotations: None,
            displacement: None,
            remote_position: None,
            remote_position_set: false,
            owner: self.owner,
        }
    }

    /// `createRemoteConstraintInput(entities, constrainedTranslations = null,
    /// constrainedRotations = null, remotePosition = null)`: entities must be
    /// faces; null masks mean all fixed; a null position means the origin
    /// (0, 0, 0) in cm.
    #[must_use]
    pub fn create_remote_constraint_input(
        &self,
        entities: Vec<EntityRef>,
        constrained_translations: Option<AxisMaskDefinition>,
        constrained_rotations: Option<AxisMaskDefinition>,
        remote_position: Option<Vector3>,
    ) -> ConstraintInput {
        ConstraintInput {
            kind: ConstraintTypes::RemoteConstraintType,
            entities,
            constrained_translations,
            constrained_rotations,
            displacement: None,
            remote_position,
            remote_position_set: remote_position.is_some(),
            owner: self.owner,
        }
    }

    /// `add(input)`: creates the constraint(s) and returns the new constraint —
    /// for a pin input with several entities, the pin created for the **last**
    /// entity.
    ///
    /// # Errors
    /// Code 3 for a null or foreign input, entities outside this model, entities
    /// that are not valid geometry for the kind (empty list, whole bodies,
    /// mixed kinds, wrong entity kind, wrong surface); code 5 for a kind the API
    /// cannot build; code 4 for a deleted entity.
    pub fn add(
        &mut self,
        input: Option<&ConstraintInput>,
        registry: &EntityRegistry,
    ) -> Result<&Constraint, SimError> {
        self.not_deleted()?;
        let Some(input) = input else {
            return Err(bad_api("the constraint input is null"));
        };
        if input.owner != self.owner {
            return Err(bad_api(
                "the constraint input was created for a different study",
            ));
        }
        let kind = input.kind;
        let entities = input.entities();
        // Step 1: every entity must belong to this simulation model.
        for e in entities {
            if registry.model_of(e.body) != Some(self.model) {
                return Err(bad_api(
                    "an entity does not belong to this simulation model",
                ));
            }
        }
        // Step 2: every entity must map to a selection of the study — all or
        // nothing: none mapping and some not mapping fail with their own messages.
        let mapped = entities
            .iter()
            .filter(|e| registry.contains(e) && !registry.is_unsupported(e))
            .count();
        // A reference that no longer resolves is a deleted entity (code 4, below).
        let deleted = entities.iter().any(|e| !registry.contains(e));
        if !deleted {
            if mapped == 0 {
                return Err(bad_api("none of the entities is valid for a constraint"));
            }
            if mapped < entities.len() {
                return Err(bad_api(
                    "one or more of the entities is not valid for a constraint",
                ));
            }
        }
        // Step 3: whole-body selections are refused, solid and sheet alike.
        if entities.iter().any(|e| e.kind == EntityKind::Body) {
            return Err(bad_api("solid bodies cannot be selected for a constraint"));
        }
        // The server check: no mixed entity kinds, and every selection passes one
        // of the kind's filter groups.
        if !entity_valid_for_kind(kind, entities, registry) {
            return Err(bad_api(
                "the entity type is not supported for this constraint kind",
            ));
        }
        // Step 4: a kind the API cannot build fails with code 5.
        if !matches!(
            kind,
            ConstraintTypes::FixedConstraintType
                | ConstraintTypes::PinConstraintType
                | ConstraintTypes::PrescribedDisplacementConstraintType
                | ConstraintTypes::FrictionlessConstraintType
                | ConstraintTypes::RemoteConstraintType
        ) {
            return Err(SimError::new(
                ErrorCode::OperationFailed,
                NOT_IMPLEMENTED_MESSAGE,
            ));
        }
        // Step 5: a deleted entity fails with code 4.
        for e in entities {
            if !registry.contains(e) {
                return Err(SimError::new(
                    ErrorCode::UnderlyingObjectDeleted,
                    "an entity of the constraint has been deleted",
                ));
            }
        }
        // The final input validation can fail; the settled kinds need nothing
        // more (§7.2 does the mask rules on existing constraints only).
        let created = build_constraints(kind, input);
        self.items.extend(created);
        Ok(self.items.last().unwrap())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn registry_with_bodies() -> (EntityRegistry, u32, u32) {
        let mut reg = EntityRegistry::new();
        let b1 = reg.add_body_in_model(1);
        let b2 = reg.add_body_in_model(2);
        (reg, b1, b2)
    }

    /// A fixed constraint on faces, edges or vertices works; whole bodies are
    /// refused; mixing kinds is refused; entities of another model are refused.
    #[test]
    fn fixed_constraint_entity_rules() {
        let (mut reg, b1, b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let edge = reg.add_entity(b1, EntityKind::Edge).unwrap();
        let vertex = reg.add_entity(b1, EntityKind::Vertex).unwrap();
        let foreign_face = reg.add_entity(b2, EntityKind::Face).unwrap();

        let mut cs = Constraints::new(OwnerId(1), 1);
        // Faces, edges, vertices each valid for Fixed.
        for ents in [vec![face], vec![edge], vec![vertex], vec![face, face]] {
            let input = cs.create_fixed_constraint_input(ents.clone(), None);
            assert!(cs.add(Some(&input), &reg).is_ok(), "{ents:?}");
        }
        // Mixed kinds refused, three kinds mixed included.
        let input = cs.create_fixed_constraint_input(vec![face, edge, vertex], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Whole body refused.
        let input = cs.create_fixed_constraint_input(vec![EntityRef::body(b1)], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Mixed kinds refused.
        let input = cs.create_fixed_constraint_input(vec![face, vertex], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Foreign model refused.
        let input = cs.create_fixed_constraint_input(vec![foreign_face], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Empty list refused.
        let input = cs.create_fixed_constraint_input(vec![], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// A pin on a vertex is rejected and a pin requires cylindrical faces;
    /// frictionless accepts planar, cylindrical and spherical faces.
    #[test]
    fn pin_and_frictionless_surface_rules() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let vertex = reg.add_entity(b1, EntityKind::Vertex).unwrap();
        let planar = reg.add_face_with_surface(b1, FaceSurface::Planar).unwrap();
        let cylindrical = reg
            .add_face_with_surface(b1, FaceSurface::Cylindrical)
            .unwrap();
        let spherical = reg
            .add_face_with_surface(b1, FaceSurface::Spherical)
            .unwrap();
        let other = reg.add_face_with_surface(b1, FaceSurface::Other).unwrap();

        let mut cs = Constraints::new(OwnerId(1), 1);
        // Pin on a vertex: rejected.
        let input = cs.create_pin_constraint_input(vec![vertex], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Pin on a non-cylindrical face: rejected.
        let input = cs.create_pin_constraint_input(vec![planar], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Pin on a cylindrical face: accepted.
        let input = cs.create_pin_constraint_input(vec![cylindrical], None);
        assert!(cs.add(Some(&input), &reg).is_ok());
        // Frictionless accepts the three surfaces.
        for f in [planar, cylindrical, spherical] {
            let input = cs.create_frictionless_constraint_input(vec![f]);
            assert!(cs.add(Some(&input), &reg).is_ok());
        }
        // Frictionless refuses an unclassified face.
        let input = cs.create_frictionless_constraint_input(vec![other]);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// A pin input with several entities creates one pin per entity and `add`
    /// returns the pin of the last entity; another kind creates one constraint
    /// holding all selections.
    #[test]
    fn multi_entity_pin_returns_last() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let c1 = reg
            .add_face_with_surface(b1, FaceSurface::Cylindrical)
            .unwrap();
        let c2 = reg
            .add_face_with_surface(b1, FaceSurface::Cylindrical)
            .unwrap();
        let c3 = reg
            .add_face_with_surface(b1, FaceSurface::Cylindrical)
            .unwrap();

        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_pin_constraint_input(vec![c1, c2, c3], None);
        let returned_last = cs.add(Some(&input), &reg).unwrap().entities()[0];
        assert_eq!(cs.count(), 3, "one pin per entity");
        assert_eq!(returned_last, c3, "the last entity's pin");
        // Each pin holds exactly one entity and starts up to date.
        for c in cs.items() {
            assert_eq!(c.entities().len(), 1);
        }
        // A single-entity pin creates one constraint holding the selection.
        let input = cs.create_pin_constraint_input(vec![c1], None);
        let before = cs.count();
        cs.add(Some(&input), &reg).unwrap();
        assert_eq!(cs.count(), before + 1);
        // A fixed constraint with two entities creates ONE constraint holding
        // all selections.
        let before = cs.count();
        let input = cs.create_fixed_constraint_input(vec![c1, c2], None);
        cs.add(Some(&input), &reg).unwrap();
        assert_eq!(cs.count(), before + 1);
        assert_eq!(cs.items()[before].entities().len(), 2);
    }

    /// A null input and an input created for a different study fail with code 3;
    /// an unknown kind fails with code 5; a deleted entity fails with code 4.
    #[test]
    fn add_input_failures() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        assert_eq!(
            cs.add(None, &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // An input stamped for another owner.
        let other = Constraints::new(OwnerId(2), 1);
        let input = other.create_fixed_constraint_input(vec![face], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // A deleted entity fails with code 4.
        let ghost = EntityRef::entity(b1, 999, EntityKind::Face);
        let input = cs.create_fixed_constraint_input(vec![ghost], None);
        assert_eq!(
            cs.add(Some(&input), &reg).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        // Out-of-range item fails with code 3.
        assert_eq!(cs.item(0).unwrap_err().code(), ErrorCode::BadApiCall);
        // itemByName: no match is null without an error; empty name fails.
        assert!(cs.item_by_name("nothing").unwrap().is_none());
        assert_eq!(
            cs.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// Fixed and Pin keep the old mask when an all-false mask is set; null
    /// fails; a valid mask is stored. Remote allows all-false translations
    /// while rotations still constrain, and fails a mask pair with nothing
    /// constrained.
    #[test]
    fn existing_constraint_mask_rules() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_fixed_constraint_input(vec![face], None);
        let idx = 0;
        cs.add(Some(&input), &reg).unwrap();

        // Default: null mask means all fixed.
        assert!(cs.items()[idx].constrained_translations().any());
        // All-false fails and keeps the old mask.
        let err = cs.items_mut()[idx]
            .set_constrained_translations(Some(AxisMaskDefinition::create(false, false, false)))
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(cs.items()[idx].constrained_translations().any());
        // Null fails.
        assert_eq!(
            cs.items_mut()[idx]
                .set_constrained_translations(None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // A valid mask is stored.
        cs.items_mut()[idx]
            .set_constrained_translations(Some(AxisMaskDefinition::create(true, false, false)))
            .unwrap();
        assert!(
            cs.items()[idx]
                .constrained_translations()
                .is_constrained_x()
        );
        assert!(
            !cs.items()[idx]
                .constrained_translations()
                .is_constrained_y()
        );
    }

    /// A new remote constraint defaults to all translations fixed, all rotations
    /// fixed (null masks mean all fixed) and position (0, 0, 0); a mask edit
    /// that would leave nothing constrained in either mask fails.
    #[test]
    fn remote_constraint_defaults_and_edits() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_remote_constraint_input(vec![face], None, None, None);
        cs.add(Some(&input), &reg).unwrap();
        let c = &cs.items()[0];
        assert!(c.constrained_translations().any());
        assert!(c.constrained_rotations().any());
        assert_eq!(c.remote_position(), Vector3::default());
        // Setting translations all-false is allowed while rotations constrain.
        cs.items_mut()[0]
            .set_constrained_translations(Some(AxisMaskDefinition::create(false, false, false)))
            .unwrap();
        assert!(!cs.items()[0].constrained_translations().any());
        // Setting rotations all-false now would leave nothing constrained: fails.
        assert_eq!(
            cs.items_mut()[0]
                .set_constrained_rotations(Some(AxisMaskDefinition::create(false, false, false)))
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // Null fails.
        assert_eq!(
            cs.items_mut()[0]
                .set_constrained_rotations(None)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    /// Input setters: null displacement and null remote position fail with code
    /// 3; NaN components are stored (no finiteness check); null masks return
    /// false without raising.
    #[test]
    fn input_setter_rules() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let cs = Constraints::new(OwnerId(1), 1);
        let mut input = cs.create_prescribed_displacement_constraint_input(vec![face], None, None);
        assert_eq!(
            input.set_displacement(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // No finiteness check on the input.
        let nan = Vector3::new(f64::NAN, 0.0, 1.0);
        assert!(input.set_displacement(Some(nan)).unwrap());
        let read = input.displacement().unwrap();
        assert!(read.x.is_nan() && read.y == 0.0 && read.z == 1.0);
        // Null mask: false without raising.
        assert!(!input.set_constrained_translations(None).unwrap());
        assert!(
            input
                .set_constrained_translations(Some(AxisMaskDefinition::create(true, true, true)))
                .unwrap()
        );
        // Remote position: null fails; set marks the position as set.
        let mut rinput = cs.create_remote_constraint_input(vec![face], None, None, None);
        assert_eq!(
            rinput.set_remote_position(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(!rinput.remote_position_set());
        rinput
            .set_remote_position(Some(Vector3::new(1.0, 2.0, 3.0)))
            .unwrap();
        assert!(rinput.remote_position_set());
        assert_eq!(rinput.remote_position(), Some(Vector3::new(1.0, 2.0, 3.0)));
    }

    /// Existing-constraint displacement and position edits reject non-finite
    /// components and keep the old value; name("") fails; renames are verbatim.
    #[test]
    fn constraint_edit_checks() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_prescribed_displacement_constraint_input(
            vec![face],
            None,
            Some(Vector3::new(1.0, 2.0, 3.0)),
        );
        cs.add(Some(&input), &reg).unwrap();
        // Non-finite displacement fails and keeps the old value.
        let err = cs.items_mut()[0]
            .set_displacement(Vector3::new(f64::INFINITY, 0.0, 0.0))
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(cs.items()[0].displacement(), Vector3::new(1.0, 2.0, 3.0));
        // A finite displacement is stored.
        cs.items_mut()[0]
            .set_displacement(Vector3::new(4.0, 5.0, 6.0))
            .unwrap();
        assert_eq!(cs.items()[0].displacement(), Vector3::new(4.0, 5.0, 6.0));
        // name("") fails; a rename is verbatim.
        assert_eq!(
            cs.items_mut()[0].set_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        cs.items_mut()[0].set_name("my constraint").unwrap();
        assert_eq!(cs.items()[0].name(), "my constraint");
        assert!(cs.item_by_name("my constraint").unwrap().is_some());
    }

    /// Deleting a constraint: the first `deleteMe()` succeeds, every member on
    /// the deleted object fails with code 4, including `deleteMe()` itself.
    #[test]
    fn deleted_constraint_members_fail() {
        let (mut reg, b1, _b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_fixed_constraint_input(vec![face], None);
        cs.add(Some(&input), &reg).unwrap();
        cs.items_mut()[0].set_name("doomed").unwrap();
        assert!(cs.items_mut()[0].delete_me().unwrap());
        assert!(!cs.items()[0].is_valid());
        assert_eq!(
            cs.items()[0].name(),
            "doomed",
            "the name still reads (no error on getters)"
        );
        assert_eq!(
            cs.items_mut()[0].delete_me().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            cs.items_mut()[0].set_name("again").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            cs.items_mut()[0]
                .set_constrained_translations(Some(AxisMaskDefinition::create(true, false, false)))
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    /// Health: a suppressed constraint reports `ExcludedHealthStatus`; after
    /// one of several target bodies is deleted it reports
    /// `LostReferenceHealthStatus` and can still be edited; after all are lost
    /// it reports `InvalidHealthStatus`.
    #[test]
    fn constraint_health_after_deletion() {
        let mut reg = EntityRegistry::new();
        let b1 = reg.add_body_in_model(1);
        let b2 = reg.add_body_in_model(1);
        let f1 = reg.add_entity(b1, EntityKind::Face).unwrap();
        let f2 = reg.add_entity(b2, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_fixed_constraint_input(vec![f1, f2], None);
        cs.add(Some(&input), &reg).unwrap();
        use crate::enums::HealthStatuses;
        assert_eq!(
            cs.items()[0].health_status(&reg),
            HealthStatuses::UpToDateHealthStatus
        );
        // Suppressed reports Excluded first.
        cs.items_mut()[0].set_suppressed(true).unwrap();
        assert_eq!(
            cs.items()[0].health_status(&reg),
            HealthStatuses::ExcludedHealthStatus
        );
        cs.items_mut()[0].set_suppressed(false).unwrap();
        // One body lost: LostReference, still editable.
        reg.remove_body(b2);
        assert_eq!(
            cs.items()[0].health_status(&reg),
            HealthStatuses::LostReferenceHealthStatus
        );
        cs.items_mut()[0]
            .set_constrained_translations(Some(AxisMaskDefinition::create(true, true, false)))
            .unwrap();
        // All lost: Invalid.
        reg.remove_body(b1);
        assert_eq!(
            cs.items()[0].health_status(&reg),
            HealthStatuses::InvalidHealthStatus
        );
    }

    /// The entities setter: empty, mixed-kind and foreign-model lists fail and
    /// keep the previous entities; a valid list replaces them.
    #[test]
    fn entities_setter_rules() {
        let (mut reg, b1, b2) = registry_with_bodies();
        let face = reg.add_entity(b1, EntityKind::Face).unwrap();
        let vertex = reg.add_entity(b1, EntityKind::Vertex).unwrap();
        let foreign = reg.add_entity(b2, EntityKind::Face).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let input = cs.create_fixed_constraint_input(vec![face], None);
        cs.add(Some(&input), &reg).unwrap();
        // Empty fails, keeps the previous.
        assert_eq!(
            cs.items_mut()[0]
                .set_entities(vec![], 1, &reg)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // Mixed kinds fail.
        assert_eq!(
            cs.items_mut()[0]
                .set_entities(vec![face, vertex], 1, &reg)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // Foreign model fails.
        assert_eq!(
            cs.items_mut()[0]
                .set_entities(vec![foreign], 1, &reg)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(cs.items()[0].entities(), &[face], "previous kept");
        // A valid list works.
        cs.items_mut()[0]
            .set_entities(
                vec![face, reg.add_entity(b1, EntityKind::Face).unwrap()],
                1,
                &reg,
            )
            .unwrap();
        assert_eq!(cs.items()[0].entities().len(), 2);
    }

    /// Selections are all or nothing, whole bodies are refused, and pins and
    /// frictionless constraints take edges only on sheet bodies.
    #[test]
    fn selection_filters() {
        let mut reg = EntityRegistry::new();
        let solid = reg.add_body_in_model(1);
        let sheet = reg.add_body_in_model(1);
        reg.mark_body_sheet(sheet);
        let cyl = reg
            .add_face_with_surface(solid, FaceSurface::Cylindrical)
            .unwrap();
        let plane = reg
            .add_face_with_surface(solid, FaceSurface::Planar)
            .unwrap();
        let solid_arc = reg.add_edge_with_curve(solid, EdgeCurve::Circular).unwrap();
        let sheet_arc = reg.add_edge_with_curve(sheet, EdgeCurve::Circular).unwrap();
        let sheet_curve = reg.add_edge_with_curve(sheet, EdgeCurve::Planar).unwrap();
        let body = reg.add_entity(solid, EntityKind::Body).unwrap();
        let mut cs = Constraints::new(OwnerId(1), 1);
        let ok = |cs: &mut Constraints, input: ConstraintInput| cs.add(Some(&input), &reg).is_ok();
        let pin = cs.create_pin_constraint_input(vec![cyl, plane], None);
        let err = cs.add(Some(&pin), &reg).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(cs.count(), 0);
        let i = cs.create_pin_constraint_input(vec![sheet_arc], None);
        assert!(ok(&mut cs, i));
        let i = cs.create_pin_constraint_input(vec![solid_arc], None);
        assert!(!ok(&mut cs, i));
        let i = cs.create_frictionless_constraint_input(vec![sheet_curve]);
        assert!(ok(&mut cs, i));
        let i = cs.create_fixed_constraint_input(vec![body], None);
        assert!(!ok(&mut cs, i));
    }
}
