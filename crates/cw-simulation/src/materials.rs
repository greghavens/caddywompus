//! Material assignments (§13): the per-study [`MaterialAssignments`] collection,
//! one [`MaterialAssignment`] entry per body of the model, and the [`Material`]
//! value the port passes around in place of a material library.
//!
//! The collection has no `add` (§13.1): the set of entries follows the bodies
//! of the model — [`MaterialAssignments::new`] seeds one entry per alive body
//! and every access syncs against the [`EntityRegistry`], so entries appear
//! and are invalidated as bodies come and go.
//!
//! # Port readings and fixtures (reported with the build, not kept in the crate)
//!
//! * A material is a value ([`Material`]: name, category, density, Young's
//!   modulus, yield strength, ultimate tensile strength — all in the §1.2
//!   internal units). The port has no material library; the caller builds a
//!   material and `assignMaterial` stores it by value.
//! * "A material without a valid definition" (assign fails, code 3): an empty
//!   name or category, or any value that is not finite.
//! * "A material that is not valid for simulation" (assign fails, code 3): the
//!   air-like case — density or Young's modulus not greater than zero, so the
//!   material has no structural role.
//! * "Out of limits for this study type" (`isMaterialValid` false, the
//!   assignment stays in place): the structural study types (linear static
//!   stress, modal frequencies, structural buckling, thermal stress) also
//!   require a positive yield strength and ultimate tensile strength; the
//!   other study types require only density and Young's modulus greater than
//!   zero. The spec gives no per-study limit table, so this is the most
//!   direct reading.
//! * `material`, `category` and `safetyFactorType` "fail with code 3 when the
//!   material identity cannot be resolved": in the port the identity is the
//!   study override, and without one the design material would have to resolve
//!   — which the port cannot do (the design material lives in the design and
//!   is not part of this API, §13 persistence note). So all three fail with
//!   code 3 while no override is set, and `safetyFactorType`'s setter fails
//!   the same way (the spec names the property, not just the getter).
//! * `isModelMaterial` and `isMaterialValid` are pure state reads: they never
//!   raise, even on an invalidated assignment. `body` is the documented null
//!   path: [`MaterialAssignment::body_ref`] returns `None` when the body
//!   cannot be resolved (it was deleted), and every other member raises code
//!   4 on that invalidated assignment (`MaterialAssignmentInvalidAfterBodyDelete`).
//! * With no override, `isMaterialValid` reports true: the design material's
//!   values are unknown to the port and are assumed in limits (fixture).
//! * No model-ownership filter: the entries follow every alive body of the
//!   registry (the port has no study-to-model binding yet; the document layer
//!   may refine this).
//! * `from_saved` is the persistence-reader path: study material overrides are
//!   stored per study (§13 persistence note) and must round-trip.

use std::collections::BTreeSet;

use crate::enums::{SafetyFactorTypes, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::reference::{EntityRef, EntityRegistry};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// Builds a code-4 (underlying object deleted) error.
fn deleted(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::UnderlyingObjectDeleted, message)
}

// -- Material (§13) --------------------------------------------------------------------

/// A simulation material: the port models a library or document material as a
/// value — its identity (name, category) and the structural properties the
/// validity rules of §13 are computed from. All values are in the §1.2
/// internal units (density kg/cm³, moduli and strengths kg/(cm·s²)).
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    pub(crate) name: String,
    pub(crate) category: String,
    /// kg/cm³.
    pub(crate) density: f64,
    /// kg/(cm·s²).
    pub(crate) youngs_modulus: f64,
    /// kg/(cm·s²).
    pub(crate) yield_strength: f64,
    /// kg/(cm·s²).
    pub(crate) ultimate_tensile_strength: f64,
    /// Poisson's ratio (dimensionless), in `[0, 0.5)`; the local solver's
    /// elasticity uses it.
    pub(crate) poisson_ratio: f64,
    /// Thermal conductivity, kg·cm/(s³·K); the local thermal solve uses it.
    pub(crate) thermal_conductivity: f64,
    /// The thermal expansion coefficient, 1/K; the local thermal stress
    /// solve uses it.
    pub(crate) thermal_expansion: f64,
    /// The specific heat, cm²/(s²·K); the local transient thermal solve
    /// uses it.
    pub(crate) specific_heat: f64,
}

/// The Poisson's ratio a material gets when none is given.
pub const DEFAULT_POISSON_RATIO: f64 = 0.3;

/// The thermal conductivity a material gets when none is given, in
/// kg·cm/(s³·K) (about 50 W/(m·K), a carbon steel).
pub const DEFAULT_THERMAL_CONDUCTIVITY: f64 = 5000.0;

/// The thermal expansion coefficient a material gets when none is given,
/// 1/K (a carbon steel).
pub const DEFAULT_THERMAL_EXPANSION: f64 = 1.2e-5;

/// The specific heat a material gets when none is given, in cm²/(s²·K)
/// (460 J/(kg·K), a carbon steel).
pub const DEFAULT_SPECIFIC_HEAT: f64 = 4.6e6;

impl Material {
    /// A material with the given identity and values; the validity rules are
    /// queried separately ([`Material::has_valid_definition`],
    /// [`Material::is_valid_for_simulation`],
    /// [`Material::within_study_limits`]).
    #[must_use]
    pub fn new(
        name: String,
        category: String,
        density: f64,
        youngs_modulus: f64,
        yield_strength: f64,
        ultimate_tensile_strength: f64,
    ) -> Self {
        Self {
            name,
            category,
            density,
            youngs_modulus,
            yield_strength,
            ultimate_tensile_strength,
            poisson_ratio: DEFAULT_POISSON_RATIO,
            thermal_conductivity: DEFAULT_THERMAL_CONDUCTIVITY,
            thermal_expansion: DEFAULT_THERMAL_EXPANSION,
            specific_heat: DEFAULT_SPECIFIC_HEAT,
        }
    }

    /// This material with Poisson's ratio `nu`.
    #[must_use]
    pub const fn with_poisson_ratio(mut self, nu: f64) -> Self {
        self.poisson_ratio = nu;
        self
    }

    /// This material with thermal conductivity `k`, kg·cm/(s³·K).
    #[must_use]
    pub const fn with_thermal_conductivity(mut self, k: f64) -> Self {
        self.thermal_conductivity = k;
        self
    }

    /// Poisson's ratio.
    #[must_use]
    pub const fn poisson_ratio(&self) -> f64 {
        self.poisson_ratio
    }

    /// The thermal conductivity, kg·cm/(s³·K).
    #[must_use]
    pub const fn thermal_conductivity(&self) -> f64 {
        self.thermal_conductivity
    }

    /// This material with thermal expansion coefficient `alpha`, 1/K.
    #[must_use]
    pub const fn with_thermal_expansion(mut self, alpha: f64) -> Self {
        self.thermal_expansion = alpha;
        self
    }

    /// The thermal expansion coefficient, 1/K.
    #[must_use]
    pub const fn thermal_expansion(&self) -> f64 {
        self.thermal_expansion
    }

    /// This material with specific heat `c`, cm²/(s²·K).
    #[must_use]
    pub const fn with_specific_heat(mut self, c: f64) -> Self {
        self.specific_heat = c;
        self
    }

    /// The specific heat, cm²/(s²·K).
    #[must_use]
    pub const fn specific_heat(&self) -> f64 {
        self.specific_heat
    }

    /// The material name; readable back verbatim after an assignment.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The material library's category name; non-empty for valid materials.
    #[must_use]
    pub fn category(&self) -> &str {
        &self.category
    }

    /// The density, kg/cm³.
    #[must_use]
    pub const fn density(&self) -> f64 {
        self.density
    }

    /// Young's modulus, kg/(cm·s²).
    #[must_use]
    pub const fn youngs_modulus(&self) -> f64 {
        self.youngs_modulus
    }

    /// The yield strength, kg/(cm·s²).
    #[must_use]
    pub const fn yield_strength(&self) -> f64 {
        self.yield_strength
    }

    /// The ultimate tensile strength, kg/(cm·s²).
    #[must_use]
    pub const fn ultimate_tensile_strength(&self) -> f64 {
        self.ultimate_tensile_strength
    }

    /// Whether the material has a valid definition: a non-empty name and
    /// category and every value finite. A material without one fails
    /// `assignMaterial` with code 3 (§13).
    #[must_use]
    pub fn has_valid_definition(&self) -> bool {
        !self.name.is_empty()
            && !self.category.is_empty()
            && self.density.is_finite()
            && self.youngs_modulus.is_finite()
            && self.yield_strength.is_finite()
            && self.ultimate_tensile_strength.is_finite()
            && (0.0..0.5).contains(&self.poisson_ratio)
            && self.thermal_conductivity.is_finite()
            && self.thermal_conductivity >= 0.0
            && self.thermal_expansion.is_finite()
            && self.thermal_expansion >= 0.0
    }

    /// Whether the material is valid for simulation at all: the air-like
    /// refusal (§13) — the density and Young's modulus must be greater than
    /// zero, so a gas-like material with no structural role fails
    /// `assignMaterial` with code 3.
    #[must_use]
    pub fn is_valid_for_simulation(&self) -> bool {
        self.has_valid_definition() && self.density > 0.0 && self.youngs_modulus > 0.0
    }

    /// Whether the material's values are within limits **for this study type**
    /// (§13 `isMaterialValid`): the structural study types (linear static
    /// stress, modal frequencies, structural buckling, thermal stress) also
    /// require a positive yield strength and ultimate tensile strength; the
    /// other study types require only the simulation-validity values (see the
    /// module notes — the spec gives no per-study limit table).
    #[must_use]
    pub fn within_study_limits(&self, study_type: StudyTypes) -> bool {
        if !self.is_valid_for_simulation() {
            return false;
        }
        match study_type {
            StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::StructuralBucklingStudyType
            | StudyTypes::ThermalStressStudyType => {
                self.yield_strength > 0.0 && self.ultimate_tensile_strength > 0.0
            }
            StudyTypes::UnknownStudyType
            | StudyTypes::ElectronicsCoolingStudyType
            | StudyTypes::ThermalStudyType
            | StudyTypes::InjectionMoldingStudyType
            | StudyTypes::GenerativeStudyType => true,
        }
    }
}

// -- MaterialAssignment (§13.2) ----------------------------------------------------------

/// The material assignment of one body of a study (§13.2).
///
/// The entry starts as the body's design material (`isModelMaterial` true,
/// `YieldStrengthSafetyFactorType`); [`MaterialAssignment::assign_material`]
/// overrides it for this study and
/// [`MaterialAssignment::revert_to_model_material`] removes the override again.
/// Deleting the body invalidates the assignment object: every member raises
/// code 4 afterwards except [`MaterialAssignment::body_ref`], which returns
/// `None` (the documented "or null if it cannot be resolved" path).
#[derive(Debug, Clone)]
pub struct MaterialAssignment {
    /// The tracked body this assignment belongs to.
    pub(crate) body: u32,
    /// The study type the assignment belongs to (the validity rules of §13
    /// are study-type specific).
    pub(crate) study_type: StudyTypes,
    /// Set when the body is deleted: the assignment object is invalidated.
    pub(crate) deleted: bool,
    /// The study override; `None` while the body uses its design material.
    pub(crate) override_material: Option<Material>,
    pub(crate) safety_factor_type: SafetyFactorTypes,
}

impl MaterialAssignment {
    /// A fresh entry for `body` in a `study_type` study: the design material
    /// (`isModelMaterial` true) with `YieldStrengthSafetyFactorType` (§13).
    pub(crate) fn new(body: u32, study_type: StudyTypes) -> Self {
        Self {
            body,
            study_type,
            deleted: false,
            override_material: None,
            safety_factor_type: SafetyFactorTypes::YieldStrengthSafetyFactorType,
        }
    }

    /// Rebuilds an entry for the persistence reader (§13 persistence note:
    /// study material overrides are stored per study and must round-trip).
    #[must_use]
    pub const fn from_saved(
        body: u32,
        study_type: StudyTypes,
        override_material: Option<Material>,
        safety_factor_type: SafetyFactorTypes,
    ) -> Self {
        Self {
            body,
            study_type,
            deleted: false,
            override_material,
            safety_factor_type,
        }
    }

    /// `body`: the design body reference, **or null when it cannot be
    /// resolved** — the body was deleted (the assignment object is then
    /// invalidated and every other member raises code 4).
    #[must_use]
    pub fn body_ref(&self) -> Option<EntityRef> {
        if self.deleted {
            None
        } else {
            Some(EntityRef::body(self.body))
        }
    }

    /// The body id the assignment tracks.
    #[must_use]
    pub const fn body(&self) -> u32 {
        self.body
    }

    /// The study type the assignment belongs to.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// `isModelMaterial`: true when the body uses its design material, false
    /// when the study overrides it. A pure state read: never raises.
    #[must_use]
    pub const fn is_model_material(&self) -> bool {
        self.override_material.is_none()
    }

    /// `material`: the override when present, otherwise the model material.
    ///
    /// # Errors
    /// Code 4 when the body was deleted (the assignment object is
    /// invalidated); code 3 while no override is set — the design material's
    /// identity cannot be resolved in the port (it lives in the design and is
    /// not part of this API, §13).
    pub fn material(&self) -> Result<&Material, SimError> {
        self.not_deleted()?;
        self.override_material
            .as_ref()
            .ok_or_else(|| bad_api("the material identity cannot be resolved"))
    }

    /// `category`: the material library's category name, non-empty for valid
    /// materials.
    ///
    /// # Errors
    /// Code 4 when the body was deleted; code 3 while no override is set (the
    /// design material's identity cannot be resolved, §13).
    pub fn category(&self) -> Result<&str, SimError> {
        self.not_deleted()?;
        let material = self
            .override_material
            .as_ref()
            .ok_or_else(|| bad_api("the material identity cannot be resolved"))?;
        Ok(material.category())
    }

    /// `safetyFactorType`: `YieldStrengthSafetyFactorType` or
    /// `UltimateTensileStrengthSafetyFactorType`.
    ///
    /// # Errors
    /// Code 4 when the body was deleted; code 3 while no override is set (the
    /// spec names `safetyFactorType` among the properties that fail when the
    /// material identity cannot be resolved; see the module notes).
    pub fn safety_factor_type(&self) -> Result<SafetyFactorTypes, SimError> {
        self.not_deleted()?;
        if self.override_material.is_none() {
            return Err(bad_api("the material identity cannot be resolved"));
        }
        Ok(self.safety_factor_type)
    }

    /// `safetyFactorType` set.
    ///
    /// # Errors
    /// Code 4 when the body was deleted; code 3 while no override is set (the
    /// spec names the property, getter and setter alike, among the failures
    /// of an unresolvable material identity).
    pub fn set_safety_factor_type(
        &mut self,
        safety_factor_type: SafetyFactorTypes,
    ) -> Result<bool, SimError> {
        self.not_deleted()?;
        if self.override_material.is_none() {
            return Err(bad_api("the material identity cannot be resolved"));
        }
        self.safety_factor_type = safety_factor_type;
        Ok(true)
    }

    /// `revertToModelMaterial()`: removes the study override. Returns true,
    /// including when the design material was already in use (no-op).
    ///
    /// # Errors
    /// Code 4 when the body was deleted.
    pub fn revert_to_model_material(&mut self) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.override_material = None;
        Ok(true)
    }

    /// `assignMaterial(material)`: overrides the body's material for this
    /// study with a library or document material (the port models it as a
    /// [`Material`] value). Returns true on success; the name reads back
    /// through [`MaterialAssignment::material`].
    ///
    /// # Errors
    /// Code 4 when the body was deleted; code 3 for a null material, for a
    /// material without a valid definition, or for a material that is not
    /// valid for simulation (the air-like refusal, §13).
    pub fn assign_material(&mut self, material: Option<&Material>) -> Result<bool, SimError> {
        self.not_deleted()?;
        let Some(material) = material else {
            return Err(bad_api("the material is null"));
        };
        if !material.has_valid_definition() {
            return Err(bad_api("the material has no valid definition"));
        }
        if !material.is_valid_for_simulation() {
            return Err(bad_api("the material is not valid for simulation"));
        }
        self.override_material = Some(material.clone());
        Ok(true)
    }

    /// `isMaterialValid`: false when the material values are out of limits
    /// for this study type (the study then cannot be solved — it also shows up
    /// as a pre-check error, §5). A pure state read: never raises. With no
    /// override the design material's values are unknown to the port and are
    /// assumed in limits (module fixture).
    #[must_use]
    pub fn is_material_valid(&self) -> bool {
        match &self.override_material {
            Some(material) => material.within_study_limits(self.study_type),
            None => true,
        }
    }

    /// Whether the assignment object is still alive: deleting the body
    /// invalidates its assignment (§13: every other member then raises code 4,
    /// and `body_ref` reads null); the job writer's persistence-view filter
    /// reads it.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(deleted(
                "the material assignment was invalidated by the body deletion",
            ))
        } else {
            Ok(())
        }
    }
}

// -- MaterialAssignments (§13.1) ---------------------------------------------------------

/// The per-study material assignment collection (§13.1): one entry per body
/// of the model, no `add` — the set of entries follows the bodies. Every
/// access syncs against the registry: bodies added since the last sync get a
/// fresh entry, and the entry of a deleted body is invalidated (it stays in
/// the persistence view [`MaterialAssignments::items`] but leaves the live
/// view `count`/`item` see).
#[derive(Debug, Clone)]
pub struct MaterialAssignments {
    pub(crate) items: Vec<MaterialAssignment>,
    pub(crate) study_type: StudyTypes,
    pub(crate) deleted: bool,
}

impl MaterialAssignments {
    /// The same density and properties apply to solids and their automatic masses.
    pub(crate) fn effective<'a>(
        &'a self,
        registry: &'a EntityRegistry,
        body: u32,
    ) -> Option<&'a Material> {
        self.items
            .iter()
            .find(|a| a.body == body && !a.deleted)
            .and_then(|a| a.override_material.as_ref())
            .or_else(|| registry.design_material(body))
    }

    /// A collection for a `study_type` study, seeded with one entry per alive
    /// body of `registry` (§13: "a new study has one entry per body").
    #[must_use]
    pub fn new(study_type: StudyTypes, registry: &EntityRegistry) -> Self {
        let items = registry
            .bodies()
            .map(|body| MaterialAssignment::new(body, study_type))
            .collect();
        Self {
            items,
            study_type,
            deleted: false,
        }
    }

    /// The study type the assignments belong to.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        self.study_type
    }

    /// The live (not invalidated) entries; `count` and `item` see only these.
    fn live(&self) -> impl Iterator<Item = &MaterialAssignment> {
        self.items.iter().filter(|a| !a.deleted)
    }

    /// Syncs the entry set with the registry: invalidates the entries of
    /// deleted bodies and adds an entry for every alive body not covered by a
    /// live entry (§13.1: the set of entries follows the bodies of the model).
    pub fn sync(&mut self, registry: &EntityRegistry) {
        for assignment in &mut self.items {
            if !assignment.deleted && !registry.has_body(assignment.body) {
                assignment.deleted = true;
            }
        }
        let covered: BTreeSet<u32> = self
            .items
            .iter()
            .filter(|a| !a.deleted)
            .map(|a| a.body)
            .collect();
        for body in registry.bodies() {
            if !covered.contains(&body) {
                self.items
                    .push(MaterialAssignment::new(body, self.study_type));
            }
        }
    }

    /// `count`: the number of entries (one per alive body after the sync).
    pub fn count(&mut self, registry: &EntityRegistry) -> usize {
        self.sync(registry);
        self.live().count()
    }

    /// `item(index)`: 0-based; **fails with code 3 when out of range**
    /// (it does not return null).
    ///
    /// # Errors
    /// Code 4 when the collection was deleted with its study; code 3 when the
    /// index is out of range.
    pub fn item(
        &mut self,
        index: usize,
        registry: &EntityRegistry,
    ) -> Result<&MaterialAssignment, SimError> {
        self.not_deleted()?;
        self.sync(registry);
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// The stored entries including invalidated ones (the persistence view).
    #[must_use]
    pub fn items(&self) -> &[MaterialAssignment] {
        &self.items
    }

    /// The stored entries including invalidated ones, mutably (edit access).
    pub fn items_mut(&mut self) -> &mut [MaterialAssignment] {
        &mut self.items
    }

    /// Marks the collection deleted (its study was deleted); every call fails
    /// with code 4 afterwards.
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(deleted(
                "the material assignment collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Steel in the §1.2 internal units: density 7.85e-3 kg/cm³,
    /// E = 2e9 (200 GPa), yield 2.5e6 (250 MPa), UTS 4e6 (400 MPa).
    fn steel() -> Material {
        Material::new(
            "Steel".to_string(),
            "Steel".to_string(),
            7.85e-3,
            2.0e9,
            2.5e6,
            4.0e6,
        )
    }

    fn lss() -> StudyTypes {
        StudyTypes::LinearStaticStressStudyType
    }

    /// A registry with three bodies.
    fn registry_with_bodies(n: usize) -> EntityRegistry {
        let mut r = EntityRegistry::new();
        for _ in 0..n {
            r.add_body();
        }
        r
    }

    // -- the collection (§13.1) --------------------------------------------------------

    #[test]
    fn new_study_seeds_one_entry_per_body() {
        let r = registry_with_bodies(3);
        let mut assignments = MaterialAssignments::new(lss(), &r);

        assert_eq!(assignments.count(&r), 3);
        for i in 0..3usize {
            let entry = assignments.item(i, &r).unwrap();
            assert!(entry.is_model_material());
            assert_eq!(entry.body(), i as u32);
            assert_eq!(entry.body_ref().unwrap(), EntityRef::body(i as u32));
        }
    }

    #[test]
    fn entries_follow_bodies() {
        let mut r = registry_with_bodies(2);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assert_eq!(assignments.count(&r), 2);

        // A body added to the model gets a fresh entry.
        let new_body = r.add_body();
        assert_eq!(assignments.count(&r), 3);
        let entry = assignments.item(2, &r).unwrap();
        assert_eq!(entry.body(), new_body);
        assert!(entry.is_model_material());

        // Deleting a body invalidates its assignment object: the live view
        // loses the entry, `body` reports null and every other member fails
        // with code 4 (MaterialAssignmentInvalidAfterBodyDelete).
        let doomed = assignments.item(1, &r).unwrap().body();
        r.remove_body(doomed);
        assert_eq!(assignments.count(&r), 2);
        assert!(assignments.items()[1].body_ref().is_none());
        assert_eq!(
            assignments.items()[1].material().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            assignments.items_mut()[1]
                .revert_to_model_material()
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    #[test]
    fn item_out_of_range_raises_code_3() {
        let r = registry_with_bodies(2);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assert_eq!(
            assignments.item(2, &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            assignments.item(5, &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(assignments.item(1, &r).is_ok());
    }

    #[test]
    fn deleted_collection_fails_with_code_4() {
        let r = registry_with_bodies(2);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assignments.set_deleted();
        assert_eq!(
            assignments.item(0, &r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    // -- assignment members (§13.2) ------------------------------------------------------

    #[test]
    fn assign_reads_back_and_revert_restores() {
        let r = registry_with_bodies(1);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assignments.sync(&r);
        let entry = &mut assignments.items_mut()[0];

        // The fresh entry: design material, yield safety factor.
        assert!(entry.is_model_material());
        assert_eq!(entry.material().unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(entry.category().unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(
            entry.safety_factor_type().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(entry.is_material_valid()); // the design material is assumed in limits

        // Assigning makes isModelMaterial false; the values read back verbatim.
        let steel = steel();
        assert!(entry.assign_material(Some(&steel)).unwrap());
        assert!(!entry.is_model_material());
        assert_eq!(entry.material().unwrap(), &steel);
        assert_eq!(entry.material().unwrap().name(), "Steel");
        assert_eq!(entry.material().unwrap().density(), 7.85e-3);
        assert_eq!(entry.category().unwrap(), "Steel");

        // Reverting restores the model material (true, §13.2).
        assert!(entry.revert_to_model_material().unwrap());
        assert!(entry.is_model_material());
        assert_eq!(entry.material().unwrap_err().code(), ErrorCode::BadApiCall);
    }

    #[test]
    fn assign_rejections() {
        let r = registry_with_bodies(1);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assignments.sync(&r);
        let entry = &mut assignments.items_mut()[0];
        let code3 = ErrorCode::BadApiCall;

        // Null fails.
        assert_eq!(entry.assign_material(None).unwrap_err().code(), code3);

        // A material without a valid definition fails: empty name, empty
        // category, non-finite values.
        let no_name = Material::new(
            String::new(),
            "Steel".to_string(),
            7.85e-3,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        assert!(!no_name.has_valid_definition());
        assert_eq!(
            entry.assign_material(Some(&no_name)).unwrap_err().code(),
            code3
        );
        let no_category = Material::new(
            "Steel".to_string(),
            String::new(),
            7.85e-3,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        assert!(!no_category.has_valid_definition());
        assert_eq!(
            entry
                .assign_material(Some(&no_category))
                .unwrap_err()
                .code(),
            code3
        );
        let nan_density = Material::new(
            "Steel".to_string(),
            "Steel".to_string(),
            f64::NAN,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        assert!(!nan_density.has_valid_definition());
        assert_eq!(
            entry
                .assign_material(Some(&nan_density))
                .unwrap_err()
                .code(),
            code3
        );

        // A material not valid for simulation fails: the air-like case —
        // density or Young's modulus not greater than zero.
        let air_like = Material::new(
            "Air".to_string(),
            "Fluid".to_string(),
            1.2e-6,
            0.0,
            0.0,
            0.0,
        );
        assert!(!air_like.is_valid_for_simulation());
        assert_eq!(
            entry.assign_material(Some(&air_like)).unwrap_err().code(),
            code3
        );
        let zero_density = Material::new(
            "Void".to_string(),
            "Other".to_string(),
            0.0,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        assert!(!zero_density.is_valid_for_simulation());
        assert_eq!(
            entry
                .assign_material(Some(&zero_density))
                .unwrap_err()
                .code(),
            code3
        );

        // The valid material still assigns after all the rejections.
        assert!(entry.assign_material(Some(&steel())).unwrap());
        assert!(!entry.is_model_material());
    }

    #[test]
    fn out_of_limits_stays_but_invalidates() {
        // A structural study: the yield strength must be positive.
        let r = registry_with_bodies(1);
        let mut structural = MaterialAssignments::new(lss(), &r);
        structural.sync(&r);
        let entry = &mut structural.items_mut()[0];
        let no_yield = Material::new(
            "Steel".to_string(),
            "Steel".to_string(),
            7.85e-3,
            2.0e9,
            0.0,
            4.0e6,
        );
        assert!(entry.assign_material(Some(&no_yield)).unwrap()); // the assignment stays
        assert!(!entry.is_model_material());
        assert!(!entry.is_material_valid()); // but the study cannot be solved

        // The same material is fine for a thermal study (module fixture: no
        // per-study limit table in the spec).
        let mut thermal = MaterialAssignments::new(StudyTypes::ThermalStudyType, &r);
        thermal.sync(&r);
        let thermal_entry = &mut thermal.items_mut()[0];
        assert!(thermal_entry.assign_material(Some(&no_yield)).unwrap());
        assert!(thermal_entry.is_material_valid());

        // A complete material is valid on the structural study too.
        let mut ok = MaterialAssignments::new(lss(), &r);
        ok.sync(&r);
        let ok_entry = &mut ok.items_mut()[0];
        assert!(ok_entry.assign_material(Some(&steel())).unwrap());
        assert!(ok_entry.is_material_valid());

        // A zero ultimate tensile strength is out of limits as well.
        let mut no_uts = MaterialAssignments::new(lss(), &r);
        no_uts.sync(&r);
        let no_uts_entry = &mut no_uts.items_mut()[0];
        let no_uts_material = Material::new(
            "Steel".to_string(),
            "Steel".to_string(),
            7.85e-3,
            2.0e9,
            2.5e6,
            -1.0,
        );
        assert!(
            no_uts_entry
                .assign_material(Some(&no_uts_material))
                .unwrap()
        );
        assert!(!no_uts_entry.is_material_valid());
    }

    #[test]
    fn safety_factor_type_rules() {
        let r = registry_with_bodies(1);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        assignments.sync(&r);
        let entry = &mut assignments.items_mut()[0];

        // Before an override the property fails with code 3 (module fixture:
        // the spec names safetyFactorType among the identity-dependent
        // properties).
        assert_eq!(
            entry.safety_factor_type().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            entry
                .set_safety_factor_type(SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );

        // With an override: the fresh entry defaults to the yield strength
        // kind, the setter switches kinds and the value reads back.
        assert!(entry.assign_material(Some(&steel())).unwrap());
        assert_eq!(
            entry.safety_factor_type().unwrap(),
            SafetyFactorTypes::YieldStrengthSafetyFactorType
        );
        assert!(
            entry
                .set_safety_factor_type(SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType)
                .unwrap()
        );
        assert_eq!(
            entry.safety_factor_type().unwrap(),
            SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType
        );

        // Reverting drops the identity again: the property fails once more.
        assert!(entry.revert_to_model_material().unwrap());
        assert_eq!(
            entry.safety_factor_type().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn invalidated_assignment_members() {
        let mut r = registry_with_bodies(1);
        let mut assignments = MaterialAssignments::new(lss(), &r);
        let body = assignments.item(0, &r).unwrap().body();
        assert!(
            assignments.items_mut()[0]
                .assign_material(Some(&steel()))
                .unwrap()
        );
        r.remove_body(body);
        assignments.sync(&r);

        let entry = &mut assignments.items_mut()[0];
        assert!(entry.body_ref().is_none()); // the documented null path
        assert_eq!(
            entry.material().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            entry.category().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            entry.safety_factor_type().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            entry
                .set_safety_factor_type(SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType)
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            entry.assign_material(Some(&steel())).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            entry.revert_to_model_material().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        // The state reads stay available.
        assert!(!entry.is_model_material());
        assert!(entry.is_material_valid());
    }

    // -- the persistence-reader path (§13 persistence note) ------------------------------

    #[test]
    fn saved_entries_round_trip() {
        // An entry saved with an override and the ultimate-tensile kind.
        let saved = MaterialAssignment::from_saved(
            0,
            lss(),
            Some(steel()),
            SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType,
        );
        assert!(!saved.is_model_material());
        assert_eq!(saved.material().unwrap(), &steel());
        assert_eq!(
            saved.safety_factor_type().unwrap(),
            SafetyFactorTypes::UltimateTensileStrengthSafetyFactorType
        );
        assert!(saved.is_material_valid());

        // An entry saved without an override is the design material.
        let plain = MaterialAssignment::from_saved(
            0,
            lss(),
            None,
            SafetyFactorTypes::YieldStrengthSafetyFactorType,
        );
        assert!(plain.is_model_material());
        assert_eq!(plain.material().unwrap_err().code(), ErrorCode::BadApiCall);
        assert!(plain.is_material_valid());
    }
}
