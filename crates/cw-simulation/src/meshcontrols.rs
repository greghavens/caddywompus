//! Local mesh controls (§12): the [`LocalMeshControls`] collection of
//! by-entities mesh refinements, their input factory, and the object rules.
//!
//! The collection is always non-null on every study (§12.1); the supported
//! study types are checked by the factory and by [`LocalMeshControls::add`].
//! Only `ByEntitiesLocalMeshControlType` with `AbsoluteSizeType` can be
//! created; `MultiplierSizeType` appears only on controls loaded from legacy
//! documents, which [`LocalMeshControl::from_legacy`] models (the persistence
//! reader round-trips both size types; a size-type value outside the API enum
//! raises an internal error, code 2, via [`size_type_from_raw`]).
//!
//! # Port readings and fixtures (reported with the build, not kept in the crate)
//!
//! * The spec's supported-study-type list names Nonlinear Static Stress, Shape
//!   Optimization, Transient Structural, Explicit, Dynamic Event Simulation and
//!   Quasi-static Event Simulation; the port's [`StudyTypes`] enum has no such
//!   variants, so the supported set is the port variants the list names
//!   (linear static stress, modal frequencies, structural buckling, thermal)
//!   plus thermal stress, which the list supports "only when standalone or
//!   linked to an Imported CFD parent study" — the port has no parent-study
//!   concept, so every thermal stress study counts as standalone (fixture).
//!   Electronics cooling and injection molding are refused (the spec's list
//!   excludes them); generative and unknown are refused by omission.
//! * Default names are the browser-node word plus the collection's running
//!   number (`MeshRefinement1`, `MeshRefinement2`, ...); the spec does not fix
//!   default mesh-control names (there is exactly one kind, so no per-kind
//!   counter is needed).
//! * The overlap rule is the documented one: a body **and a face** of the same
//!   body (string key `SimMeshRefinementBodyAndEntityOverlap`). A body and an
//!   edge of the same body are not documented as overlapping and are allowed.
//! * No simulation-model ownership rule is documented for mesh controls (unlike
//!   loads §8.1 or point masses §11.3): an entity resolves when the registry
//!   contains it, whatever model the body belongs to.
//! * The object `entities` setter enforces only the documented empty-list rule;
//!   the overlap and resolution rules are documented for the factory and `add`.
//! * `itemByName("")` returns null (§12 pins it), overriding the shared
//!   empty-name rule of §1.2 that the other collections apply.
//! * The mesh size must be finite and greater than zero; the spec enumerates
//!   0.0, negatives and NaN, and +inf is refused too as not a usable size.
//! * The input setters return false on an invalid argument without raising
//!   (the shared setter convention); the object setters raise code 3.

use crate::constraints::OwnerId;
use crate::enums::{HealthStatuses, LocalMeshControlTypes, LocalMeshSizeTypes, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::reference::{EntityKind, EntityRef, EntityRegistry, object_health};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// Whether a mesh size (cm, or a dimensionless scale factor) is usable: finite
/// and greater than zero (§12).
fn valid_mesh_size(mesh_size: f64) -> bool {
    mesh_size.is_finite() && mesh_size > 0.0
}

/// The study types the by-entities local mesh control supports (§12.1); see
/// the module notes for the port reading of the list.
fn study_type_supported(study_type: StudyTypes) -> bool {
    match study_type {
        StudyTypes::LinearStaticStressStudyType
        | StudyTypes::ModalFrequenciesStudyType
        | StudyTypes::StructuralBucklingStudyType
        | StudyTypes::ThermalStudyType
        | StudyTypes::ThermalStressStudyType => true,
        StudyTypes::ElectronicsCoolingStudyType
        | StudyTypes::InjectionMoldingStudyType
        | StudyTypes::GenerativeStudyType
        | StudyTypes::UnknownStudyType => false,
    }
}

/// Decodes a raw size-type value from legacy data (§12 parity note): a value
/// outside the API enum raises an internal error (code 2).
///
/// # Errors
/// Code 2 for a value the [`LocalMeshSizeTypes`] enum does not name.
pub fn size_type_from_raw(value: u32) -> Result<LocalMeshSizeTypes, SimError> {
    match value {
        0 => Ok(LocalMeshSizeTypes::UnknownLocalMeshSizeType),
        1 => Ok(LocalMeshSizeTypes::AbsoluteSizeType),
        2 => Ok(LocalMeshSizeTypes::MultiplierSizeType),
        other => Err(SimError::new(
            ErrorCode::InternalValidation,
            format!("the local mesh size type {other} is outside the API enum"),
        )),
    }
}

/// The §12 overlap rule: an entity list containing a body **and** a face of
/// that same body fails (string key `SimMeshRefinementBodyAndEntityOverlap`).
/// A body and an edge of the same body are not documented and are allowed (see
/// the module notes).
fn check_overlap(entities: &[EntityRef]) -> Result<(), SimError> {
    let bodies: std::collections::BTreeSet<u32> = entities
        .iter()
        .filter(|e| e.kind == EntityKind::Body)
        .map(|e| e.body)
        .collect();
    if entities
        .iter()
        .any(|e| e.kind == EntityKind::Face && bodies.contains(&e.body))
    {
        return Err(bad_api(
            "the control contains a body and a face of the same body (SimMeshRefinementBodyAndEntityOverlap)",
        ));
    }
    Ok(())
}

/// The §12 resolution rule: every entity must resolve; an entity that was
/// deleted (its body is gone) fails with code 4, one that never resolved with
/// code 3.
fn check_resolution(entities: &[EntityRef], registry: &EntityRegistry) -> Result<(), SimError> {
    for e in entities {
        if registry.contains(e) {
            continue;
        }
        if registry.was_deleted_body(e.body) {
            return Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "an entity of the control was deleted",
            ));
        }
        return Err(bad_api("an entity of the control does not resolve"));
    }
    Ok(())
}

// -- LocalMeshControlInput (§12.2) ------------------------------------------------

/// A local mesh control input: the base `LocalMeshControlInput` and its
/// `LocalMeshControlByEntitiesInput` subclass in one struct with a
/// [`LocalMeshControlTypes`] discriminator (the port models the input classes
/// as one type, the same convention as [`crate::loads::LoadInput`]).
///
/// `type` is always `ByEntitiesLocalMeshControlType` for factory-built inputs;
/// a directly built input can carry any kind, and `add` refuses one that is
/// not `ByEntitiesLocalMeshControlType` ("wrong input class").
///
/// `meshSizeType` is get-only and always `AbsoluteSizeType` (only absolute
/// size can be created); the legacy `MultiplierSizeType` never flows through
/// an input.
#[derive(Debug, Clone, PartialEq)]
pub struct LocalMeshControlInput {
    kind: LocalMeshControlTypes,
    /// The identity stamp: an input created for a different study fails with
    /// code 3 at `add` (§12).
    owner: OwnerId,
    /// Faces, edges and/or bodies, mixed kinds allowed, at least one; the
    /// factory requires a non-empty list and `add` re-checks it.
    entities: Vec<EntityRef>,
    /// cm for Absolute (an element length); > 0.
    mesh_size: f64,
    /// Always `AbsoluteSizeType` (get-only member).
    size_type: LocalMeshSizeTypes,
}

impl LocalMeshControlInput {
    /// An input of the given kind stamped with `owner`; the entity list is
    /// empty, the mesh size 0.0 and the size type `AbsoluteSizeType` until the
    /// setters fill them in.
    #[must_use]
    pub const fn new(kind: LocalMeshControlTypes, owner: OwnerId) -> Self {
        Self {
            kind,
            owner,
            entities: Vec::new(),
            mesh_size: 0.0,
            size_type: LocalMeshSizeTypes::AbsoluteSizeType,
        }
    }

    /// `type`: the input's local mesh control kind ([`LocalMeshControlInput`]'s
    /// only documented member).
    #[must_use]
    pub const fn mesh_control_type(&self) -> LocalMeshControlTypes {
        self.kind
    }

    /// `entities`: faces, edges and/or bodies, mixed kinds allowed; setting an
    /// empty array fails (returns false).
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set: an empty array fails (returns false without raising);
    /// the resolution and overlap rules are checked at `add`.
    pub fn set_entities(&mut self, entities: Vec<EntityRef>) -> Result<bool, SimError> {
        if entities.is_empty() {
            return Ok(false);
        }
        self.entities = entities;
        Ok(true)
    }

    /// `meshSizeType`: always `AbsoluteSizeType` (get-only; only absolute size
    /// can be created).
    #[must_use]
    pub const fn mesh_size_type(&self) -> LocalMeshSizeTypes {
        self.size_type
    }

    /// `meshSize`: cm (an element length for Absolute), greater than zero.
    #[must_use]
    pub const fn mesh_size(&self) -> f64 {
        self.mesh_size
    }

    /// `meshSize` set: the value must be finite and greater than zero,
    /// otherwise the set fails (returns false without raising).
    pub fn set_mesh_size(&mut self, mesh_size: f64) -> Result<bool, SimError> {
        if !valid_mesh_size(mesh_size) {
            return Ok(false);
        }
        self.mesh_size = mesh_size;
        Ok(true)
    }
}

// -- LocalMeshControl (§12.2) ------------------------------------------------------

/// A local mesh control: the base object and its `LocalMeshControlByEntities`
/// subclass in one type (the port models the object classes as one type).
#[derive(Debug, Clone)]
pub struct LocalMeshControl {
    pub(crate) kind: LocalMeshControlTypes,
    pub(crate) name: String,
    pub(crate) suppressed: bool,
    pub(crate) deleted: bool,
    /// Faces, edges and/or bodies, mixed kinds allowed, at least one.
    pub(crate) entities: Vec<EntityRef>,
    /// `AbsoluteSizeType` for controls created through the factory and `add`;
    /// `MultiplierSizeType` only for controls loaded from legacy documents
    /// ([`LocalMeshControl::from_legacy`]).
    pub(crate) size_type: LocalMeshSizeTypes,
    /// cm for Absolute (an element length); a dimensionless scale factor for
    /// Multiplier; greater than zero.
    pub(crate) mesh_size: f64,
}

impl LocalMeshControl {
    /// Builds a control for the persistence reader (§12 parity note: legacy
    /// documents must round-trip `MultiplierSizeType`, although only Absolute
    /// can be created). The size type is taken as given and the mesh size is
    /// stored as-is; a raw size-type value outside the API enum must be
    /// rejected by the reader with [`size_type_from_raw`] (code 2).
    #[must_use]
    pub const fn from_legacy(
        kind: LocalMeshControlTypes,
        name: String,
        entities: Vec<EntityRef>,
        size_type: LocalMeshSizeTypes,
        mesh_size: f64,
    ) -> Self {
        Self {
            kind,
            name,
            suppressed: false,
            deleted: false,
            entities,
            size_type,
            mesh_size,
        }
    }

    /// `type`: `ByEntitiesLocalMeshControlType`.
    #[must_use]
    pub const fn mesh_control_type(&self) -> LocalMeshControlTypes {
        self.kind
    }

    /// `name`: **fails with code 4 on a stale handle** after [`delete_me`];
    /// renames read back verbatim.
    pub fn name(&self) -> Result<&str, SimError> {
        self.not_deleted()?;
        Ok(&self.name)
    }

    /// `name` set: an empty name fails with code 3; a deleted control fails
    /// with code 4.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the local mesh control name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `isSuppressed`: a suppressed control is excluded from **meshing**.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isSuppressed` set; no control kind is documented as unsupported for
    /// suppression, so the port returns true.
    pub fn set_suppressed(&mut self, suppressed: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.suppressed = suppressed;
        Ok(true)
    }

    /// `entities`: faces, edges and/or bodies, mixed kinds allowed.
    #[must_use]
    pub fn entities(&self) -> &[EntityRef] {
        &self.entities
    }

    /// `entities` set: an empty array fails with code 3. The overlap and
    /// resolution rules are documented for the factory and `add` only (see the
    /// module notes); a deleted control fails with code 4.
    pub fn set_entities(&mut self, entities: Vec<EntityRef>) -> Result<bool, SimError> {
        self.not_deleted()?;
        if entities.is_empty() {
            return Err(bad_api("the entity list is empty"));
        }
        self.entities = entities;
        Ok(true)
    }

    /// `meshSizeType`: `AbsoluteSizeType` for new controls;
    /// `MultiplierSizeType` only for controls loaded from legacy documents.
    #[must_use]
    pub const fn mesh_size_type(&self) -> LocalMeshSizeTypes {
        self.size_type
    }

    /// `meshSize`: cm (an element length for Absolute); a dimensionless scale
    /// factor applied to the default size for Multiplier.
    #[must_use]
    pub const fn mesh_size(&self) -> f64 {
        self.mesh_size
    }

    /// `meshSize` set: the value must be finite and greater than zero
    /// (0.0, negative and NaN fail with code 3), whatever the size type; a
    /// deleted control fails with code 4.
    pub fn set_mesh_size(&mut self, mesh_size: f64) -> Result<bool, SimError> {
        self.not_deleted()?;
        if !valid_mesh_size(mesh_size) {
            return Err(bad_api(
                "the mesh size must be finite and greater than zero",
            ));
        }
        self.mesh_size = mesh_size;
        Ok(true)
    }

    /// `healthStatus`: recomputed on every query — suppressed reports
    /// `ExcludedHealthStatus`, otherwise the re-resolution of the entity set.
    #[must_use]
    pub fn health_status(&self, registry: &EntityRegistry) -> HealthStatuses {
        object_health(&self.entities, registry, self.suppressed)
    }

    /// `deleteMe()`: after deletion, the stale handle fails with code 4 (§12).
    pub fn delete_me(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.deleted = true;
        Ok(true)
    }

    /// Whether the API object is still alive (§12: a deleted control fails
    /// every handle call with code 4); the job writer filters on it.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the local mesh control has been deleted",
            ))
        } else {
            Ok(())
        }
    }
}

// -- LocalMeshControls (§12.1) -------------------------------------------------------

/// The per-study local mesh control collection (§12.1): always non-null on
/// every study; the supported study types are checked by the factory and by
/// [`LocalMeshControls::add`].
#[derive(Debug, Clone)]
pub struct LocalMeshControls {
    pub(crate) items: Vec<LocalMeshControl>,
    pub(crate) owner: OwnerId,
    pub(crate) study_type: StudyTypes,
    pub(crate) deleted: bool,
    /// The running number for the next default name (one kind, so no per-kind
    /// counter; see the module notes).
    pub(crate) next_name: u32,
}

impl LocalMeshControls {
    /// A collection over a study's type; `owner` stamps the inputs the factory
    /// creates.
    #[must_use]
    pub const fn new(owner: OwnerId, study_type: StudyTypes) -> Self {
        Self {
            items: Vec::new(),
            owner,
            study_type,
            deleted: false,
            next_name: 1,
        }
    }

    /// The live (not deleted) controls; `count`, `item` and `itemByName` see
    /// only these (browser order).
    fn live(&self) -> impl Iterator<Item = &LocalMeshControl> {
        self.items.iter().filter(|c| !c.deleted)
    }

    /// `count`: the number of local mesh controls.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().count()
    }

    /// `item(index)`: **raises** (code 3) when the index is out of range.
    pub fn item(&self, index: usize) -> Result<&LocalMeshControl, SimError> {
        self.not_deleted()?;
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: the **first** control with that name in browser
    /// order (duplicate names are allowed), case-sensitive; null — without an
    /// error — when not found or when the name is empty (§12 pins the empty
    /// name here, overriding the shared rule of §1.2).
    pub fn item_by_name(&self, name: &str) -> Result<Option<&LocalMeshControl>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Ok(None);
        }
        Ok(self.live().find(|c| c.name == name))
    }

    /// The stored controls including deleted ones (the persistence view).
    #[must_use]
    pub fn items(&self) -> &[LocalMeshControl] {
        &self.items
    }

    /// The stored controls including deleted ones, mutably (edit access).
    pub fn items_mut(&mut self) -> &mut [LocalMeshControl] {
        &mut self.items
    }

    /// Marks the collection deleted (its study was deleted); every call fails
    /// with code 4 afterwards.
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the local mesh control collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    // -- the input factory (§12.1) -------------------------------------------------

    /// `createByEntitiesLocalMeshControlInput(entities[], meshSize,
    /// sizeType = AbsoluteSizeType)`: builds the base input (cast to
    /// `LocalMeshControlByEntitiesInput` for the specific members); the port
    /// models it as [`LocalMeshControlInput`].
    ///
    /// `entities` may be faces, edges and/or bodies, mixed kinds allowed, at
    /// least one; `meshSize` is in cm and must be greater than zero; the size
    /// type must be `AbsoluteSizeType` (the API default — "only absolute size
    /// can be created").
    ///
    /// # Errors
    /// Code 3 for an unsupported study type, an empty entity list, a size type
    /// other than Absolute, an invalid size type, or a size not greater than
    /// zero; code 4 for a deleted collection.
    pub fn create_by_entities_local_mesh_control_input(
        &self,
        entities: Vec<EntityRef>,
        mesh_size: f64,
        size_type: LocalMeshSizeTypes,
    ) -> Result<LocalMeshControlInput, SimError> {
        self.not_deleted()?;
        if !study_type_supported(self.study_type) {
            return Err(bad_api(
                "local mesh controls are not supported on this study type",
            ));
        }
        if entities.is_empty() {
            return Err(bad_api("the entity list is null or empty"));
        }
        match size_type {
            LocalMeshSizeTypes::AbsoluteSizeType => {}
            LocalMeshSizeTypes::MultiplierSizeType => {
                return Err(bad_api("only absolute size can be created"));
            }
            LocalMeshSizeTypes::UnknownLocalMeshSizeType => {
                return Err(bad_api("the size type is invalid"));
            }
        }
        if !valid_mesh_size(mesh_size) {
            return Err(bad_api(
                "the mesh size must be finite and greater than zero",
            ));
        }
        let mut input = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            self.owner,
        );
        input.entities = entities;
        input.mesh_size = mesh_size;
        Ok(input)
    }

    // -- add (§12.1) ------------------------------------------------------------------

    /// `add(input)`: creates the control (the base `LocalMeshControl`, cast to
    /// `LocalMeshControlByEntities`).
    ///
    /// # Errors
    /// Code 3 for a null input, a wrong input class (not
    /// `ByEntitiesLocalMeshControlType`), an unsupported study type, an input
    /// of another study, an empty entity list, the body-and-face-of-the-same-body
    /// overlap, an unresolvable entity, or an invalid mesh size; code 4 for a
    /// deleted entity (its body is gone) or a deleted collection.
    pub fn add(
        &mut self,
        input: Option<&LocalMeshControlInput>,
        registry: &EntityRegistry,
    ) -> Result<&LocalMeshControl, SimError> {
        self.not_deleted()?;
        let Some(input) = input else {
            return Err(bad_api("the local mesh control input is null"));
        };
        if input.owner != self.owner {
            return Err(bad_api("the input was created for a different study"));
        }
        if input.mesh_control_type() != LocalMeshControlTypes::ByEntitiesLocalMeshControlType {
            return Err(bad_api(
                "the input class is not a by-entities local mesh control",
            ));
        }
        if !study_type_supported(self.study_type) {
            return Err(bad_api(
                "local mesh controls are not supported on this study type",
            ));
        }
        if input.entities().is_empty() {
            return Err(bad_api("the entity list is empty"));
        }
        check_overlap(input.entities())?;
        if !valid_mesh_size(input.mesh_size()) {
            return Err(bad_api(
                "the mesh size must be finite and greater than zero",
            ));
        }
        check_resolution(input.entities(), registry)?;
        let name = format!("MeshRefinement{}", self.next_name);
        self.next_name += 1;
        let control = LocalMeshControl {
            kind: LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            name,
            suppressed: false,
            deleted: false,
            entities: input.entities().to_vec(),
            size_type: input.mesh_size_type(),
            mesh_size: input.mesh_size(),
        };
        self.items.push(control);
        Ok(&self.items[self.items.len() - 1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn owner() -> OwnerId {
        OwnerId(1)
    }

    fn lss() -> StudyTypes {
        StudyTypes::LinearStaticStressStudyType
    }

    /// A registry with two bodies, each carrying a planar face and a circular
    /// edge.
    fn fixture() -> (EntityRegistry, EntityRef, EntityRef, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let b0 = r.add_body();
        let f0 = r
            .add_face_with_surface(b0, crate::reference::FaceSurface::Planar)
            .expect("face");
        let e0 = r
            .add_edge_with_curve(b0, crate::reference::EdgeCurve::Circular)
            .expect("edge");
        let b1 = r.add_body();
        let f1 = r
            .add_face_with_surface(b1, crate::reference::FaceSurface::Cylindrical)
            .expect("face");
        (r, f0, e0, f1, EntityRef::body(b1))
    }

    // -- the factory (§12.1) ---------------------------------------------------------

    #[test]
    fn factory_rules() {
        let mc = LocalMeshControls::new(owner(), lss());
        let (_r, f0, e0, _f1, _body) = fixture();

        // The supported study types build the input.
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0, e0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert_eq!(
            input.mesh_control_type(),
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType
        );
        assert_eq!(input.entities(), &[f0, e0]);
        assert_eq!(input.mesh_size(), 0.5);
        assert_eq!(input.mesh_size_type(), LocalMeshSizeTypes::AbsoluteSizeType);

        // Electronics cooling, injection molding, generative and unknown study
        // types fail with code 3.
        for st in [
            StudyTypes::ElectronicsCoolingStudyType,
            StudyTypes::InjectionMoldingStudyType,
            StudyTypes::GenerativeStudyType,
            StudyTypes::UnknownStudyType,
        ] {
            let mc2 = LocalMeshControls::new(owner(), st);
            assert_eq!(
                mc2.create_by_entities_local_mesh_control_input(
                    vec![f0],
                    0.5,
                    LocalMeshSizeTypes::AbsoluteSizeType
                )
                .unwrap_err()
                .code(),
                ErrorCode::BadApiCall
            );
        }
        // Thermal stress counts as standalone in the port (module fixture).
        let thermal_stress = LocalMeshControls::new(owner(), StudyTypes::ThermalStressStudyType);
        assert!(
            thermal_stress
                .create_by_entities_local_mesh_control_input(
                    vec![f0],
                    0.5,
                    LocalMeshSizeTypes::AbsoluteSizeType
                )
                .is_ok()
        );

        // An empty entity list fails.
        assert_eq!(
            mc.create_by_entities_local_mesh_control_input(
                vec![],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType
            )
            .unwrap_err()
            .code(),
            ErrorCode::BadApiCall
        );
        // A Multiplier size type fails ("only absolute size can be created");
        // an unknown size type fails too.
        let err = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::MultiplierSizeType,
            )
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("only absolute size"));
        assert_eq!(
            mc.create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::UnknownLocalMeshSizeType
            )
            .unwrap_err()
            .code(),
            ErrorCode::BadApiCall
        );
        // A size not greater than zero fails.
        for bad in [0.0, -0.5, f64::NAN, f64::INFINITY] {
            assert_eq!(
                mc.create_by_entities_local_mesh_control_input(
                    vec![f0],
                    bad,
                    LocalMeshSizeTypes::AbsoluteSizeType
                )
                .unwrap_err()
                .code(),
                ErrorCode::BadApiCall
            );
        }
    }

    // -- add (§12.1) -------------------------------------------------------------------

    #[test]
    fn add_stores_and_defaults() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0, e0],
                1.25,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();

        let control = mc.add(Some(&input), &r).unwrap().clone();
        assert_eq!(control.name().unwrap(), "MeshRefinement1");
        assert_eq!(
            control.mesh_control_type(),
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType
        );
        assert_eq!(control.entities(), &[f0, e0]);
        assert_eq!(control.mesh_size(), 1.25);
        assert_eq!(
            control.mesh_size_type(),
            LocalMeshSizeTypes::AbsoluteSizeType
        );
        assert!(!control.is_suppressed());
        assert_eq!(mc.count(), 1);

        // The next default name carries on.
        let input2 = mc
            .create_by_entities_local_mesh_control_input(
                vec![_f1],
                2.0,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        let second = mc.add(Some(&input2), &r).unwrap().clone();
        assert_eq!(second.name().unwrap(), "MeshRefinement2");
        assert_eq!(mc.count(), 2);
    }

    #[test]
    fn add_rejections() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, _e0, _f1, _body) = fixture();
        let bad = ErrorCode::BadApiCall;

        // A null input fails.
        assert_eq!(mc.add(None, &r).unwrap_err().code(), bad);

        // An input of another study fails.
        let other = LocalMeshControls::new(OwnerId(2), lss())
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert_eq!(mc.add(Some(&other), &r).unwrap_err().code(), bad);

        // A wrong input class fails.
        let mut wrong_class =
            LocalMeshControlInput::new(LocalMeshControlTypes::UnknownLocalMeshControlType, owner());
        wrong_class.set_entities(vec![f0]).unwrap();
        wrong_class.set_mesh_size(0.5).unwrap();
        assert_eq!(mc.add(Some(&wrong_class), &r).unwrap_err().code(), bad);

        // An empty entity list fails.
        let mut empty = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        empty.set_mesh_size(0.5).unwrap();
        assert_eq!(mc.add(Some(&empty), &r).unwrap_err().code(), bad);

        // The body-and-face overlap of the same body fails.
        let overlap = mc
            .create_by_entities_local_mesh_control_input(
                vec![EntityRef::body(f0.body), f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        let err = mc.add(Some(&overlap), &r).unwrap_err();
        assert_eq!(err.code(), bad);
        assert!(
            err.message()
                .contains("SimMeshRefinementBodyAndEntityOverlap")
        );

        // An invalid mesh size fails at add: the input setter refuses invalid
        // values, so the reachable path is a directly built input whose size
        // was never set (the default is 0.0).
        let mut no_size = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        no_size.set_entities(vec![f0]).unwrap();
        assert_eq!(no_size.mesh_size(), 0.0);
        assert_eq!(mc.add(Some(&no_size), &r).unwrap_err().code(), bad);

        // An unsupported study type fails at add as well.
        let modal_ok = LocalMeshControls::new(owner(), StudyTypes::ModalFrequenciesStudyType);
        let injection = LocalMeshControls::new(owner(), StudyTypes::InjectionMoldingStudyType);
        let mut injection_input = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        injection_input.set_entities(vec![f0]).unwrap();
        injection_input.set_mesh_size(0.5).unwrap();
        assert!(
            modal_ok
                .create_by_entities_local_mesh_control_input(
                    vec![f0],
                    0.5,
                    LocalMeshSizeTypes::AbsoluteSizeType
                )
                .is_ok()
        );
        let mut mc_injection = injection;
        assert_eq!(
            mc_injection
                .add(Some(&injection_input), &r)
                .unwrap_err()
                .code(),
            bad
        );

        // The valid input still adds after all the rejections.
        let good = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert!(mc.add(Some(&good), &r).is_ok());
    }

    #[test]
    fn overlap_rule_allows_mixed_and_cross_body() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, e0, _f1, body1) = fixture();

        // Faces, edges and bodies are allowed mixed; the body of one body
        // beside a face of another is not an overlap.
        let mixed = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0, e0, body1],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert!(mc.add(Some(&mixed), &r).is_ok());

        // A body beside a face of a *different* body is fine too (f0 belongs
        // to the first body, body1 to the second).
        let mut mc2 = LocalMeshControls::new(owner(), lss());
        let cross = mc2
            .create_by_entities_local_mesh_control_input(
                vec![body1, f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert!(mc2.add(Some(&cross), &r).is_ok());

        // A body and an edge of the same body are not documented as
        // overlapping (module fixture): allowed. e0 belongs to the first
        // body, so the pair below is a body+edge of one body.
        let mut mc3 = LocalMeshControls::new(owner(), lss());
        let mut pair = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        pair.set_entities(vec![EntityRef::body(e0.body), e0])
            .unwrap();
        pair.set_mesh_size(0.5).unwrap();
        assert!(mc3.add(Some(&pair), &r).is_ok());
    }

    #[test]
    fn resolution_codes_3_and_4() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (mut r, f0, _e0, _f1, body) = fixture();

        // A reference that never resolved fails with code 3.
        let never = mc
            .create_by_entities_local_mesh_control_input(
                vec![EntityRef::entity(99, 5, EntityKind::Face)],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        assert_eq!(
            mc.add(Some(&never), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        // A reference to a deleted body fails with code 4 (§12).
        let deleted_input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        r.remove_body(f0.body);
        let err = mc.add(Some(&deleted_input), &r).unwrap_err();
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);

        // A body reference to the deleted body also fails with code 4.
        let body_input = mc
            .create_by_entities_local_mesh_control_input(
                vec![body],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        r.remove_body(body.body);
        assert_eq!(
            mc.add(Some(&body_input), &r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    // -- collection members (§12.1) ----------------------------------------------------

    #[test]
    fn item_and_name_rules() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, _e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input), &r).unwrap();

        // item(count) and larger fail.
        assert_eq!(mc.item(1).unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(mc.item(2).unwrap_err().code(), ErrorCode::BadApiCall);

        // itemByName(""): null without an error; a missing name: null.
        assert!(mc.item_by_name("").unwrap().is_none());
        assert!(mc.item_by_name("MeshRefinement2").unwrap().is_none());
        assert!(mc.item_by_name("meshrefinement1").unwrap().is_none());
        assert!(mc.item_by_name("MeshRefinement1").unwrap().is_some());

        // Duplicate names are allowed; itemByName returns the first. Rename
        // the second control onto the first one's name.
        let input2 = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                1.0,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input2), &r).unwrap();
        mc.items_mut()[1].set_name("MeshRefinement1").unwrap();
        let found = mc.item_by_name("MeshRefinement1").unwrap().unwrap();
        // The first in browser order: the control with mesh size 0.5.
        assert_eq!(found.mesh_size(), 0.5);
        assert_eq!(mc.count(), 2);
    }

    #[test]
    fn collection_deleted_fails_with_code_4() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, _e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input), &r).unwrap();

        mc.set_deleted();
        let deleted = ErrorCode::UnderlyingObjectDeleted;
        assert_eq!(mc.item(0).unwrap_err().code(), deleted);
        assert_eq!(
            mc.item_by_name("MeshRefinement1").unwrap_err().code(),
            deleted
        );
        assert_eq!(mc.add(Some(&input), &r).unwrap_err().code(), deleted);
        assert_eq!(
            mc.create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType
            )
            .unwrap_err()
            .code(),
            deleted
        );
    }

    // -- object members (§12.2) --------------------------------------------------------

    #[test]
    fn object_setter_rules() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input), &r).unwrap();

        let control = &mut mc.items_mut()[0];
        // The mesh size setter rejects 0.0, negatives and NaN with code 3.
        for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                control.set_mesh_size(invalid).unwrap_err().code(),
                ErrorCode::BadApiCall
            );
        }
        assert_eq!(control.mesh_size(), 0.5);
        assert!(control.set_mesh_size(2.5).unwrap());
        assert_eq!(control.mesh_size(), 2.5);

        // name("") fails; a rename reads back verbatim.
        assert_eq!(
            control.set_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(control.set_name("Fine Mesh").unwrap());
        assert_eq!(control.name().unwrap(), "Fine Mesh");

        // The entities setter: an empty array fails with code 3; mixed kinds
        // are allowed.
        assert_eq!(
            control.set_entities(vec![]).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(control.set_entities(vec![f0, e0]).unwrap());
        assert_eq!(control.entities(), &[f0, e0]);

        // Suppression.
        assert!(control.set_suppressed(true).unwrap());
        assert!(control.is_suppressed());
    }

    #[test]
    fn stale_handles_fail_with_code_4() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, _e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input), &r).unwrap();

        assert!(mc.items_mut()[0].delete_me().unwrap());
        assert_eq!(mc.count(), 0);

        let deleted = &mut mc.items_mut()[0];
        let code4 = ErrorCode::UnderlyingObjectDeleted;
        assert_eq!(deleted.name().unwrap_err().code(), code4);
        assert_eq!(deleted.delete_me().unwrap_err().code(), code4);
        assert_eq!(deleted.set_name("X").unwrap_err().code(), code4);
        assert_eq!(deleted.set_mesh_size(1.0).unwrap_err().code(), code4);
        assert_eq!(deleted.set_entities(vec![f0]).unwrap_err().code(), code4);
        assert_eq!(deleted.set_suppressed(true).unwrap_err().code(), code4);
    }

    #[test]
    fn health_follows_suppression_and_geometry_loss() {
        let mut mc = LocalMeshControls::new(owner(), lss());
        let (mut r, f0, _e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        mc.add(Some(&input), &r).unwrap();

        // Live references: not excluded.
        assert_ne!(
            mc.item(0).unwrap().health_status(&r),
            HealthStatuses::ExcludedHealthStatus
        );
        // Suppressed: Excluded.
        mc.items_mut()[0].set_suppressed(true).unwrap();
        assert_eq!(
            mc.item(0).unwrap().health_status(&r),
            HealthStatuses::ExcludedHealthStatus
        );
        // Removing the target body loses the references: Invalid.
        mc.items_mut()[0].set_suppressed(false).unwrap();
        r.remove_body(f0.body);
        assert_eq!(
            mc.item(0).unwrap().health_status(&r),
            HealthStatuses::InvalidHealthStatus
        );
    }

    // -- the legacy size-type round trip (§12 parity note) ------------------------------

    #[test]
    fn legacy_multiplier_round_trip_and_raw_decoding() {
        // A legacy control keeps its Multiplier size type and mesh size.
        let control = LocalMeshControl::from_legacy(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            "Legacy".to_string(),
            vec![EntityRef::body(3)],
            LocalMeshSizeTypes::MultiplierSizeType,
            1.75,
        );
        assert_eq!(
            control.mesh_size_type(),
            LocalMeshSizeTypes::MultiplierSizeType
        );
        assert_eq!(control.mesh_size(), 1.75);
        // The mesh size setter still validates on a Multiplier control (the
        // scale factor must be greater than zero too).
        let mut control = control;
        assert_eq!(
            control.set_mesh_size(0.0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(control.set_mesh_size(2.0).unwrap());
        assert_eq!(control.mesh_size(), 2.0);

        // Raw decoding: the enum values decode; anything else raises code 2.
        assert_eq!(
            size_type_from_raw(0).unwrap(),
            LocalMeshSizeTypes::UnknownLocalMeshSizeType
        );
        assert_eq!(
            size_type_from_raw(1).unwrap(),
            LocalMeshSizeTypes::AbsoluteSizeType
        );
        assert_eq!(
            size_type_from_raw(2).unwrap(),
            LocalMeshSizeTypes::MultiplierSizeType
        );
        for raw in [3u32, 4, 999] {
            assert_eq!(
                size_type_from_raw(raw).unwrap_err().code(),
                ErrorCode::InternalValidation
            );
        }
    }

    // -- the input setters (§12.2) -------------------------------------------------------

    #[test]
    fn input_setter_rules() {
        let mc = LocalMeshControls::new(owner(), lss());
        let (r, f0, _e0, _f1, _body) = fixture();
        let input = mc
            .create_by_entities_local_mesh_control_input(
                vec![f0],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        let mut input = input;

        // Setting an empty entity array fails (returns false).
        assert!(!input.set_entities(vec![]).unwrap());
        assert_eq!(input.entities(), &[f0]);
        // Setting an invalid mesh size fails (returns false).
        assert!(!input.set_mesh_size(0.0).unwrap());
        assert!(!input.set_mesh_size(-1.0).unwrap());
        assert!(!input.set_mesh_size(f64::NAN).unwrap());
        assert_eq!(input.mesh_size(), 0.5);
        // Valid sets read back.
        assert!(input.set_entities(vec![f0]).unwrap());
        assert!(input.set_mesh_size(1.5).unwrap());
        assert_eq!(input.mesh_size(), 1.5);

        // A directly built input defaults to Absolute and an empty list; add
        // refuses the empty list.
        let mut direct = LocalMeshControlInput::new(
            LocalMeshControlTypes::ByEntitiesLocalMeshControlType,
            owner(),
        );
        direct.set_mesh_size(0.5).unwrap();
        assert_eq!(
            direct.mesh_size_type(),
            LocalMeshSizeTypes::AbsoluteSizeType
        );
        assert!(direct.entities().is_empty());
        let mut mc2 = LocalMeshControls::new(owner(), lss());
        assert_eq!(
            mc2.add(Some(&direct), &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }
}
