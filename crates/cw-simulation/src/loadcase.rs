//! Load cases (§5.3): the per-study `LoadCases` collection and the
//! [`LoadCase`] objects, each owning its [`Constraints`] and [`Loads`]
//! collections.
//!
//! A study always keeps at least one load case: the last one cannot be deleted
//! (it is cleared and re-initialised instead), cannot be suppressed, and a new
//! load case holds no constraints and exactly one gravity load — the study's
//! default global load.
//!
//! Settled readings of the spec (port fixtures, listed as open spec questions
//! in the final report):
//!
//! * The study types that allow several load cases are not fixed by the spec
//!   beyond "for example static stress" (§5.3). The implemented set is the
//!   structural analysis types whose point-mass and connector lists (§5.1)
//!   include them: linear static stress, modal frequencies, thermal stress and
//!   structural buckling. Thermal studies refuse every structural load (§8),
//!   so they cannot hold the mandatory gravity load and are not supported;
//!   electronics cooling, generative and unknown types are not supported.
//! * The default load case name is the English word pair with the running
//!   number and no space (§4.4: "the tests read it back as the English word
//!   pair followed by `1` with no space"), e.g. `LoadCase1`.
//! * The default gravity acceleration is 9.81 m/s^2 in the -Z direction,
//!   981 cm/s^2 in internal units; the spec fixes no value.

use cw_math::Vector3;

use crate::constraints::{Constraints, OwnerId};
use crate::enums::{HealthStatuses, StudyTypes};
use crate::error::{ErrorCode, SimError};
use crate::loads::Loads;
use crate::reference::EntityRegistry;

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// The default load case name: the English word pair with the running number
/// and no space (§4.4). The spec does not fix the word pair beyond that; this
/// is the port's documented fixture.
const LOAD_CASE_NAME_WORD: &str = "LoadCase";

/// The default gravity acceleration of a load case's gravity load: 9.81 m/s^2
/// in the -Z direction, in internal units (cm/s^2). The spec fixes no default
/// value or direction; this is the port's documented fixture.
pub const DEFAULT_GRAVITY_ACCELERATION: Vector3 = Vector3::new(0.0, 0.0, -981.0);

/// Whether the study type allows several load cases (§5.3). The spec fixes only
/// that static stress supports them and the other types refuse `add` with code
/// 3; the set below is the port's documented fixture (see the module docs).
#[must_use]
pub const fn supports_multiple_load_cases(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::ThermalStressStudyType
            | StudyTypes::StructuralBucklingStudyType
    )
}

/// Whether the study type supports copying load cases (§5.3 `clone`: it fails
/// when the type does not support several load cases *or* copying). No type is
/// documented as supporting several load cases without supporting their copy,
/// so both checks share one predicate.
#[must_use]
pub const fn supports_load_case_copy(study_type: StudyTypes) -> bool {
    supports_multiple_load_cases(study_type)
}

/// The active load case state (§5.3 `isActive` / `activate()`): the
/// collection owns it and every load case consults or updates it, so exactly
/// one load case is active at any time. The state stores the load case's
/// stable id; 0 means none.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveLoadCase {
    pub(crate) active_id: u64,
}

impl ActiveLoadCase {
    /// A state with no active load case.
    #[must_use]
    pub const fn new() -> Self {
        Self { active_id: 0 }
    }

    /// The active load case's id; 0 when none is active.
    #[must_use]
    pub const fn active_id(&self) -> u64 {
        self.active_id
    }

    /// Makes the load case with this id the active one.
    pub const fn set(&mut self, id: u64) {
        self.active_id = id;
    }
}

impl Default for ActiveLoadCase {
    fn default() -> Self {
        Self::new()
    }
}

/// A load case (§5.3): a name, the owned [`Constraints`] and [`Loads`]
/// collections, the suppression and visibility flags, and a stable id the
/// owning [`LoadCases`] collection hands out.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadCase {
    /// The stable identity within the owning collection (1-based).
    pub(crate) id: u64,
    pub(crate) name: String,
    /// Stamps the input factories of the owned collections.
    pub(crate) owner: OwnerId,
    /// The simulation model every entity of the owned items must belong to.
    pub(crate) model: u32,
    pub(crate) study_type: StudyTypes,
    pub(crate) constraints: Constraints,
    pub(crate) loads: Loads,
    pub(crate) suppressed: bool,
    pub(crate) visible: bool,
    pub(crate) deleted: bool,
}

impl LoadCase {
    fn create(id: u64, name: String, owner: OwnerId, model: u32, study_type: StudyTypes) -> Self {
        Self {
            id,
            name,
            owner,
            model,
            study_type,
            constraints: Constraints::new(owner, model),
            loads: Loads::new(owner, model, study_type),
            suppressed: false,
            visible: true,
            deleted: false,
        }
    }

    /// The stable id the owning collection assigned.
    #[must_use]
    pub const fn id(&self) -> u64 {
        self.id
    }

    /// Assigns the stable id within the owning collection (§5.1 study clone:
    /// a copied load case keeps its name but gets a fresh id).
    #[allow(dead_code)] // driven by Study::clone_of via LoadCases::copy_live_from
    pub(crate) const fn assign_id(&mut self, id: u64) {
        self.id = id;
    }

    /// `name`: get/set. Names are not required to be unique and are not
    /// validated beyond the empty check (§5.3): spaces, quotes and duplicate
    /// names are all accepted.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `set_name`: an empty name fails with code 3 (the shared name rule of
    /// §1.2); every other name is kept verbatim.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the load case name is empty"));
        }
        self.name = name.to_string();
        Ok(true)
    }

    /// `constraints`: the owned constraint collection.
    #[must_use]
    pub const fn constraints(&self) -> &Constraints {
        &self.constraints
    }

    /// `constraints`, mutably.
    pub fn constraints_mut(&mut self) -> &mut Constraints {
        &mut self.constraints
    }

    /// `loads`: the owned load collection.
    #[must_use]
    pub const fn loads(&self) -> &Loads {
        &self.loads
    }

    /// `loads`, mutably.
    pub fn loads_mut(&mut self) -> &mut Loads {
        &mut self.loads
    }

    /// `isActive`: whether this is the active load case. A deleted load case
    /// is never active.
    #[must_use]
    pub fn is_active(&self, active: &ActiveLoadCase) -> bool {
        !self.deleted && self.id == active.active_id()
    }

    /// `activate()`: makes this the active load case; returns true on success.
    /// Suppressing is not a reason to refuse (the spec fixes none).
    ///
    /// # Errors
    /// Code 4 for a deleted load case.
    pub fn activate(&mut self, active: &mut ActiveLoadCase) -> Result<bool, SimError> {
        self.not_deleted()?;
        active.set(self.id);
        Ok(true)
    }

    /// `isSuppressed`: a suppressed load case is left out of solving and
    /// reports `ExcludedHealthStatus`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// `isVisible`: the group visibility. Hiding the load case hides all its
    /// items (an item's effective visibility is its own flag combined with the
    /// group flag, [`crate::loads::Load::is_visible_in`]); showing it restores
    /// each item's own visibility flag, which hiding never overwrote.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.visible
    }

    /// `set_visible`: the group visibility flag.
    ///
    /// # Errors
    /// Code 4 for a deleted load case.
    pub fn set_visible(&mut self, visible: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        self.visible = visible;
        Ok(true)
    }

    /// `healthStatus`: the most severe status among its loads and constraints,
    /// judged from the solve's point of view. A suppressed load case reports
    /// `ExcludedHealthStatus` whatever its items hold.
    ///
    /// # Errors
    /// Code 4 for a deleted load case.
    pub fn health_status(&self, registry: &EntityRegistry) -> Result<HealthStatuses, SimError> {
        self.not_deleted()?;
        if self.suppressed {
            return Ok(HealthStatuses::ExcludedHealthStatus);
        }
        let mut worst = HealthStatuses::UpToDateHealthStatus;
        for c in self.constraints.items() {
            if c.is_valid() {
                worst = more_severe(worst, c.health_status(registry));
            }
        }
        for i in 0..self.loads.count() {
            worst = more_severe(worst, self.loads.item(i)?.health_status(registry));
        }
        Ok(worst)
    }

    /// Whether the API object is still alive.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the load case has been deleted",
            ))
        } else {
            Ok(())
        }
    }
}

/// The severity ranking behind `LoadCase::health_status`: "the most severe
/// status among its loads and constraints, judged from the solve's point of
/// view" (§5.3). Invalid outranks unsupported geometry, which outranks a lost
/// reference, then excluded, then up to date; unknown is least. The spec does
/// not rank the statuses beyond the rule itself (open spec question).
fn severity(h: HealthStatuses) -> u8 {
    match h {
        HealthStatuses::InvalidHealthStatus => 5,
        HealthStatuses::UnsupportedGeometryHealthStatus => 4,
        HealthStatuses::LostReferenceHealthStatus => 3,
        HealthStatuses::ExcludedHealthStatus => 2,
        HealthStatuses::UpToDateHealthStatus => 1,
        HealthStatuses::UnknownHealthStatus => 0,
    }
}

fn more_severe(a: HealthStatuses, b: HealthStatuses) -> HealthStatuses {
    if severity(b) > severity(a) { b } else { a }
}

/// The default global load of a new load case: exactly one gravity load
/// (§5.3). A thermal study refuses every structural load (§8), so its load
/// cases hold no loads instead.
fn add_default_gravity(lc: &mut LoadCase, registry: &EntityRegistry) -> Result<(), SimError> {
    if lc.study_type == StudyTypes::ThermalStudyType {
        return Ok(());
    }
    let Some(input) = lc
        .loads
        .create_gravity_load_input(DEFAULT_GRAVITY_ACCELERATION)
    else {
        return Err(bad_api("the default gravity load could not be created"));
    };
    lc.loads.add(Some(&input), registry)?;
    Ok(())
}

/// The per-study `LoadCases` collection (§5.3): a study always has at least
/// one load case, adding one never changes the active load case, and deleting
/// the last one re-initialises it instead.
///
/// Not `Clone`: the inherent `clone` (the API's `LoadCase.clone()`, with an
/// index argument) must not be shadowed by `Clone::clone` in method-call
/// position.
#[derive(Debug, PartialEq)]
pub struct LoadCases {
    pub(crate) owner: OwnerId,
    /// The simulation model every entity of the items must belong to.
    pub(crate) model: u32,
    pub(crate) study_type: StudyTypes,
    /// Every load case ever created; deleted ones stay in place (their members
    /// fail with code 4) and are hidden from the live view.
    pub(crate) items: Vec<LoadCase>,
    /// The active load case state shared with every [`LoadCase`].
    pub(crate) active: ActiveLoadCase,
    /// The next stable id; ids start at 1, so 0 in [`ActiveLoadCase`] means
    /// none.
    pub(crate) next_id: u64,
    pub(crate) deleted: bool,
}

impl LoadCases {
    /// A collection over a study's model and type; the first load case is
    /// created by [`init_default`](Self::init_default) when the study is
    /// created (§4.4).
    #[must_use]
    pub const fn new(owner: OwnerId, model: u32, study_type: StudyTypes) -> Self {
        Self {
            owner,
            model,
            study_type,
            items: Vec::new(),
            active: ActiveLoadCase::new(),
            next_id: 1,
            deleted: false,
        }
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the load case collection has been deleted",
            ))
        } else {
            Ok(())
        }
    }

    /// The live (not deleted) load cases; `count`, `item`, `itemByName` and
    /// the active lookup see only these.
    fn live(&self) -> impl Iterator<Item = &LoadCase> {
        self.items.iter().filter(|lc| !lc.deleted)
    }

    /// The positions of the live load cases in `items`, in `item` order.
    fn live_positions(&self) -> Vec<usize> {
        self.items
            .iter()
            .enumerate()
            .filter(|(_, lc)| !lc.deleted)
            .map(|(i, _)| i)
            .collect()
    }

    /// `count`: the number of live load cases.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live().count()
    }

    /// `item(index)`: 0-based over the live load cases; out of range fails
    /// with code 3.
    pub fn item(&self, index: usize) -> Result<&LoadCase, SimError> {
        self.not_deleted()?;
        let count = self.live().count();
        self.live()
            .nth(index)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: case-sensitive, first match in `item` order; null
    /// without an error when nothing matches; an empty name fails with code 3.
    pub fn item_by_name(&self, name: &str) -> Result<Option<&LoadCase>, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(self.live().find(|lc| lc.name == name))
    }

    /// The active load case; `None` while the collection holds none (before
    /// [`init_default`](Self::init_default) runs).
    ///
    /// # Errors
    /// Code 4 for a deleted collection.
    pub fn active_load_case(&self) -> Result<Option<&LoadCase>, SimError> {
        self.not_deleted()?;
        Ok(self.live().find(|lc| lc.id == self.active.active_id()))
    }

    /// The active load case state (shared with every [`LoadCase`]).
    #[must_use]
    pub const fn active_state(&self) -> &ActiveLoadCase {
        &self.active
    }

    /// The active load case state, mutably.
    pub fn active_state_mut(&mut self) -> &mut ActiveLoadCase {
        &mut self.active
    }

    /// The stored load cases (the collection's own list, deleted ones included).
    #[must_use]
    pub fn items(&self) -> &[LoadCase] {
        &self.items
    }

    /// The stored load cases, mutably.
    pub fn items_mut(&mut self) -> &mut [LoadCase] {
        &mut self.items
    }

    /// Marks the collection deleted (the owning study was deleted, §5.1):
    /// every member fails with code 4 afterwards.
    pub fn set_deleted(&mut self) {
        self.deleted = true;
    }

    /// Deep-copies the live load cases of `source` into `self` (§5.1 study
    /// clone: the copy has the same number of load cases, each copied load
    /// case keeps the source load case's name and the same number of loads
    /// and constraints). The copies get fresh stable ids; the copied collection
    /// mirrors the source's active load case — or the first live one when the
    /// source holds no live load case with the active id.
    ///
    /// # Errors
    /// Code 4 for a deleted source collection.
    #[allow(dead_code)] // driven by Study::clone_of, which document.rs calls
    pub(crate) fn copy_live_from(&mut self, source: &Self) -> Result<(), SimError> {
        source.not_deleted()?;
        let mut active_copy: Option<u64> = None;
        for lc in source.items.iter().filter(|lc| !lc.deleted) {
            let mut copy = lc.clone();
            copy.assign_id(self.next_id);
            self.next_id += 1;
            if lc.id == source.active.active_id() {
                active_copy = Some(copy.id);
            }
            self.items.push(copy);
        }
        let Some(active_id) = active_copy.or_else(|| self.items.first().map(|lc| lc.id)) else {
            return Ok(());
        };
        self.active.set(active_id);
        Ok(())
    }

    /// The smallest `LoadCaseN` that differs from every existing load case
    /// name (§5.3: the auto-generated name differs from every existing load
    /// case name). Numbers are reused once a name stops existing.
    fn next_auto_name(&self) -> String {
        let mut n = 1u64;
        loop {
            let candidate = format!("{LOAD_CASE_NAME_WORD}{n}");
            if !self.live().any(|lc| lc.name == candidate) {
                return candidate;
            }
            n += 1;
        }
    }

    /// Creates the study's first load case and activates it (§4.4: a new study
    /// is populated with one load case). Unlike [`add`](Self::add) this is the
    /// study-creation path, so it activates the new load case: a study always
    /// has an active load case. It runs for **every** study type — the several-
    /// load-case support only gates further [`add`](Self::add) calls.
    ///
    /// # Errors
    /// Code 3 when the study already has load cases; code 4 for a deleted
    /// collection; the gravity load's own error otherwise.
    pub fn init_default(&mut self, registry: &EntityRegistry) -> Result<(), SimError> {
        self.not_deleted()?;
        if self.live().count() > 0 {
            return Err(bad_api("the study already has load cases"));
        }
        let id = self.create_load_case("", registry)?.id;
        self.active.set(id);
        Ok(())
    }

    /// `add(name = "")`: creates a load case with **no constraints and exactly
    /// one load, a gravity load** (§5.3). An empty name gets an auto-generated
    /// non-empty name that differs from every existing load case name; an
    /// explicit name is kept verbatim. Adding does **not** change which load
    /// case is active.
    ///
    /// # Errors
    /// Code 3 when the study type does not allow several load cases (the count
    /// stays 1); code 4 for a deleted collection; the gravity load's own error
    /// otherwise (nothing is created in that case).
    pub fn add(&mut self, name: &str, registry: &EntityRegistry) -> Result<&LoadCase, SimError> {
        self.not_deleted()?;
        if !supports_multiple_load_cases(self.study_type) {
            return Err(bad_api(
                "the study type does not support several load cases",
            ));
        }
        self.create_load_case(name, registry)
    }

    /// The shared creation body of [`init_default`](Self::init_default) and
    /// [`add`](Self::add): resolves the name, creates the load case, adds its
    /// default gravity load, and appends it.
    fn create_load_case(
        &mut self,
        name: &str,
        registry: &EntityRegistry,
    ) -> Result<&LoadCase, SimError> {
        let resolved = if name.is_empty() {
            self.next_auto_name()
        } else {
            name.to_string()
        };
        let mut lc = LoadCase::create(
            self.next_id,
            resolved,
            self.owner,
            self.model,
            self.study_type,
        );
        self.next_id += 1;
        add_default_gravity(&mut lc, registry)?;
        self.items.push(lc);
        Ok(self.items.last().expect("just pushed"))
    }

    /// `LoadCase.deleteMe()` (collection side, because the last-load-case and
    /// active-repoint rules need the siblings): `index` addresses the live
    /// load cases in `item` order.
    ///
    /// The **last** load case is not deleted: it is cleared and re-initialised
    /// in place (no constraints, exactly one gravity load), so the study always
    /// keeps one and the count stays unchanged. Any other deletion marks the
    /// load case and its owned collections deleted; if the deleted load case
    /// was the active one, `item(0)` becomes active.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 4 for a deleted collection; the
    /// re-initialised gravity load's own error otherwise.
    pub fn delete_me(&mut self, index: usize, registry: &EntityRegistry) -> Result<bool, SimError> {
        self.not_deleted()?;
        let positions = self.live_positions();
        let Some(&pos) = positions.get(index) else {
            return Err(bad_api(format!(
                "index {index} is out of the range 0..{}",
                positions.len()
            )));
        };
        if positions.len() == 1 {
            // The last load case: cleared and re-initialised (§5.3). The name
            // and the active state are kept; the suppression flag resets.
            let lc = &mut self.items[pos];
            lc.constraints.clear();
            lc.loads.clear();
            lc.suppressed = false;
            add_default_gravity(lc, registry)?;
            return Ok(true);
        }
        let id = self.items[pos].id;
        self.items[pos].deleted = true;
        self.items[pos].constraints.set_deleted();
        self.items[pos].loads.set_deleted();
        if self.active.active_id() == id
            && let Some(first) = self.items.iter().find(|lc| !lc.deleted)
        {
            // item(0) becomes active (§5.3).
            self.active.set(first.id);
        }
        Ok(true)
    }

    /// `LoadCase.clone()` (collection side): copies the load case — including
    /// its loads and constraints, with the same types, target entities and
    /// suppression states — into the same study. The copy is not active and
    /// gets a different name (`<source name> (N)`, the first N that differs
    /// from every existing load case name).
    ///
    /// The spec also suppresses in the copy the loads that may only be active
    /// in one load case (`SimCloneLCOnlyOneAttributeAllowed`); it fixes no
    /// load kind the study overrule refuses, so the port's fixture refuses
    /// none and the copy never suppresses (open spec question).
    ///
    /// # Errors
    /// Code 3 when the study type does not support several load cases or
    /// copying load cases, or for an out-of-range index; code 4 for a deleted
    /// collection.
    pub fn clone(&mut self, index: usize) -> Result<&LoadCase, SimError> {
        self.not_deleted()?;
        if !supports_multiple_load_cases(self.study_type) {
            return Err(bad_api(
                "the study type does not support several load cases",
            ));
        }
        if !supports_load_case_copy(self.study_type) {
            return Err(bad_api(
                "the study type does not support copying load cases",
            ));
        }
        let positions = self.live_positions();
        let Some(&pos) = positions.get(index) else {
            return Err(bad_api(format!(
                "index {index} is out of the range 0..{}",
                positions.len()
            )));
        };
        let mut copy = self.items[pos].clone();
        let id = self.next_id;
        self.next_id += 1;
        copy.id = id;
        let source_name = self.items[pos].name.clone();
        let existing: Vec<&str> = self.live().map(|lc| lc.name.as_str()).collect();
        copy.name = clone_name(&source_name, &existing);
        // The copy is a new load case: not suppressed, visible, and not active
        // (the active state holds the source's id, the copy a fresh one).
        copy.suppressed = false;
        copy.visible = true;
        copy.deleted = false;
        self.items.push(copy);
        Ok(self.items.last().expect("just pushed"))
    }

    /// `LoadCase.isSuppressed` setter (collection side, because the last-
    /// unsuppressed rule needs the siblings): `index` addresses the live load
    /// cases in `item` order.
    ///
    /// Suppressing the **last unsuppressed load case** fails with code 3 and
    /// changes nothing; suppressing any other load case — active or not — is
    /// allowed.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index or the last-unsuppressed rejection;
    /// code 4 for a deleted collection.
    pub fn set_suppressed(&mut self, index: usize, suppressed: bool) -> Result<bool, SimError> {
        self.not_deleted()?;
        let positions = self.live_positions();
        let Some(&pos) = positions.get(index) else {
            return Err(bad_api(format!(
                "index {index} is out of the range 0..{}",
                positions.len()
            )));
        };
        if suppressed
            && self
                .items
                .iter()
                .filter(|lc| !lc.deleted && !lc.suppressed)
                .count()
                == 1
            && !self.items[pos].suppressed
        {
            return Err(bad_api(
                "the last unsuppressed load case cannot be suppressed",
            ));
        }
        self.items[pos].suppressed = suppressed;
        Ok(true)
    }
}

/// The clone name: the source name followed by ` (N)` for the first N whose
/// candidate differs from every existing name (the spec's own suffix idiom).
fn clone_name(source: &str, existing: &[&str]) -> String {
    let mut n = 1u64;
    loop {
        let candidate = format!("{source} ({n})");
        if !existing.contains(&candidate.as_str()) {
            return candidate;
        }
        n += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{ConstraintTypes, LoadTypes};
    use crate::reference::{EntityRef, FaceSurface};

    fn owner() -> OwnerId {
        OwnerId(1)
    }

    /// A registry with one body in model 0 carrying a planar face, a cylindrical
    /// face and a circular edge.
    fn registry_with_body() -> (EntityRegistry, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r
            .add_face_with_surface(body, FaceSurface::Planar)
            .expect("face");
        let edge = r
            .add_edge_with_curve(body, crate::reference::EdgeCurve::Circular)
            .expect("edge");
        (r, face, edge)
    }

    /// `init_default` creates the first load case: named `LoadCase1`, no
    /// constraints, exactly one gravity load with the default acceleration,
    /// and active. A second `init_default` fails with code 3.
    #[test]
    fn default_load_case_creation() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        assert_eq!(lcs.count(), 1);
        let lc = lcs.item(0).unwrap();
        assert_eq!(lc.name(), "LoadCase1");
        assert_eq!(lc.constraints().count(), 0);
        assert_eq!(lc.loads().count(), 1);
        let gravity = lc.loads().item(0).unwrap();
        assert_eq!(gravity.kind(), LoadTypes::GravityLoadType);
        assert_eq!(gravity.acceleration(), Some(DEFAULT_GRAVITY_ACCELERATION));
        assert!(lcs.active_load_case().unwrap().is_some());
        assert!(lc.is_active(lcs.active_state()));

        let err = lcs.init_default(&r).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(lcs.count(), 1);
    }

    /// `add` creates a load case with no constraints and exactly one gravity
    /// load, keeps an explicit name verbatim, and does not change the active
    /// load case (§5.3).
    #[test]
    fn add_keeps_name_and_active_unchanged() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let first_id = lcs.item(0).unwrap().id();

        let added_id = lcs.add("Static 2", &r).unwrap().id();
        assert_eq!(lcs.count(), 2);
        assert_eq!(lcs.item(1).unwrap().name(), "Static 2");
        assert_eq!(lcs.item(1).unwrap().constraints().count(), 0);
        assert_eq!(lcs.item(1).unwrap().loads().count(), 1);
        assert_eq!(
            lcs.item(1).unwrap().loads().item(0).unwrap().kind(),
            LoadTypes::GravityLoadType
        );
        // Adding does not change the active load case.
        assert_eq!(lcs.active_load_case().unwrap().unwrap().id(), first_id);
        assert!(!lcs.item(1).unwrap().is_active(lcs.active_state()));
        assert_eq!(added_id, lcs.item(1).unwrap().id());
    }

    /// The auto-generated name is the word pair with the smallest running
    /// number that differs from every existing load case name; numbers are
    /// reused once a name stops existing (§5.3).
    #[test]
    fn auto_names_are_first_free() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        assert_eq!(lcs.add("", &r).unwrap().name(), "LoadCase2");
        assert_eq!(lcs.add("", &r).unwrap().name(), "LoadCase3");
        // Rename the second away: LoadCase2 is free again.
        lcs.items_mut()[1].set_name("Renamed").unwrap();
        assert_eq!(lcs.add("", &r).unwrap().name(), "LoadCase2");
    }

    /// Study types that do not allow several load cases refuse `add` with code
    /// 3 and the count stays 1 (§5.3).
    #[test]
    fn unsupported_types_refuse_add() {
        for study_type in [
            StudyTypes::ThermalStudyType,
            StudyTypes::ElectronicsCoolingStudyType,
            StudyTypes::GenerativeStudyType,
            StudyTypes::UnknownStudyType,
        ] {
            let (r, _face, _edge) = registry_with_body();
            let mut lcs = LoadCases::new(owner(), 0, study_type);
            lcs.init_default(&r).unwrap();
            let err = lcs.add("More", &r).unwrap_err();
            assert_eq!(err.code(), ErrorCode::BadApiCall, "{study_type:?}");
            assert_eq!(lcs.count(), 1);
        }
    }

    /// A thermal study's load cases hold no loads: the gravity default is
    /// refused there (§8 structural rejection), so the initial load case stays
    /// empty instead of failing.
    #[test]
    fn thermal_initial_load_case_has_no_gravity() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::ThermalStudyType);
        lcs.init_default(&r).unwrap();
        assert_eq!(lcs.count(), 1);
        assert_eq!(lcs.item(0).unwrap().loads().count(), 0);
    }

    /// `item` out of range fails with code 3; `itemByName` is case-sensitive,
    /// first-match, empty name fails with code 3, no match returns null without
    /// an error (§5.3).
    #[test]
    fn item_and_item_by_name_rules() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();

        assert!(lcs.item(1).is_err());
        assert_eq!(lcs.item(1).unwrap_err().code(), ErrorCode::BadApiCall);

        assert!(
            lcs.item_by_name("loadcase1").unwrap().is_none(),
            "case-sensitive"
        );
        assert!(lcs.item_by_name("LoadCase1").unwrap().is_some());
        assert_eq!(
            lcs.item_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );

        // Duplicate names are allowed; itemByName returns the first match:
        // rename the second load case onto the first one's name.
        lcs.add("Dup", &r).unwrap();
        lcs.items_mut()[1].set_name("LoadCase1").unwrap();
        let found = lcs.item_by_name("LoadCase1").unwrap().unwrap();
        assert_eq!(found.id(), lcs.item(0).unwrap().id());
    }

    /// Names are not validated beyond the empty check: spaces-only, quotes,
    /// angle brackets, ampersands and duplicates all succeed; the empty name
    /// fails with code 3 (§5.3).
    #[test]
    fn name_validation_is_empty_only() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let lc = &mut lcs.items_mut()[0];
        assert!(lc.set_name("   ").unwrap());
        assert!(lc.set_name("<a'b&c>").unwrap());
        assert_eq!(lc.name(), "<a'b&c>");
        assert_eq!(lc.set_name("").unwrap_err().code(), ErrorCode::BadApiCall);
    }

    /// Suppressing the last unsuppressed load case fails with code 3 and
    /// changes nothing (§5.3 `LoadCaseSuppressLastRejected`); any other load
    /// case — active or not — can be suppressed.
    #[test]
    fn suppress_last_unsuppressed_rejected() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();

        // One load case: it is the last unsuppressed one.
        let err = lcs.set_suppressed(0, true).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(!lcs.item(0).unwrap().is_suppressed());

        // With a second load case, suppressing either is allowed.
        lcs.add("Second", &r).unwrap();
        assert!(
            lcs.set_suppressed(0, true).unwrap(),
            "active may be suppressed"
        );
        assert!(lcs.item(0).unwrap().is_suppressed());
        let err = lcs.set_suppressed(1, true).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall, "now the last one");
        assert!(!lcs.item(1).unwrap().is_suppressed());

        // Unsupspressing is free.
        assert!(lcs.set_suppressed(0, false).unwrap());
        assert!(!lcs.item(0).unwrap().is_suppressed());
    }

    /// Deleting the last load case clears and re-initialises it in place: the
    /// count stays 1, the load case holds no constraints and exactly one
    /// gravity load, and it stays active (§5.3 `LoadCaseDelete`).
    #[test]
    fn delete_last_reinitialises() {
        let (r, face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        // Fill it with a constraint and an extra load.
        let lc = &mut lcs.items_mut()[0];
        let input = lc
            .constraints()
            .create_fixed_constraint_input(vec![face], None);
        lc.constraints_mut().add(Some(&input), &r).unwrap();
        let lin = lc
            .loads()
            .create_linear_global_load_input(Vector3::new(1.0, 0.0, 0.0))
            .unwrap();
        lc.loads_mut().add(Some(&lin), &r).unwrap();
        assert_eq!(lcs.item(0).unwrap().constraints().count(), 1);
        assert_eq!(lcs.item(0).unwrap().loads().count(), 2);

        assert!(lcs.delete_me(0, &r).unwrap());
        assert_eq!(lcs.count(), 1, "the study always keeps one");
        let lc = lcs.item(0).unwrap();
        assert_eq!(lc.constraints().count(), 0);
        assert_eq!(lc.loads().count(), 1);
        assert_eq!(
            lc.loads().item(0).unwrap().kind(),
            LoadTypes::GravityLoadType
        );
        assert!(lc.is_active(lcs.active_state()), "stays active");
        assert!(lc.is_valid());
    }

    /// Deleting a non-last load case marks it and its owned collections
    /// deleted; if it was active, `item(0)` becomes active (§5.3). Calls on
    /// the deleted load case and its children fail with code 4.
    #[test]
    fn delete_non_last_repoints_active() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let second_id = lcs.add("Second", &r).unwrap().id();

        // Delete the active (first) load case.
        assert!(lcs.delete_me(0, &r).unwrap());
        assert_eq!(lcs.count(), 1);
        let remaining = lcs.item(0).unwrap();
        assert_eq!(remaining.id(), second_id);
        assert!(
            remaining.is_active(lcs.active_state()),
            "item(0) becomes active"
        );
        assert!(remaining.is_valid(), "remaining is alive");

        // The deleted load case's own members fail with code 4.
        let deleted = &mut lcs.items_mut()[0];
        assert!(!deleted.is_valid());
        assert_eq!(
            deleted.set_name("Nope").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.health_status(&r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        // Its owned collections are deleted too: every member fails with code 4.
        assert_eq!(
            deleted
                .loads_mut()
                .add_hydrostatic_pressure(Vec::new(), 1.0, &r)
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted
                .constraints_mut()
                .set_visible(false)
                .unwrap_err()
                .code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    /// Deleting a non-active load case leaves the active one untouched.
    #[test]
    fn delete_inactive_keeps_active() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let first_id = lcs.item(0).unwrap().id();
        lcs.add("Second", &r).unwrap();

        assert!(lcs.delete_me(1, &r).unwrap());
        assert_eq!(lcs.count(), 1);
        assert_eq!(lcs.active_load_case().unwrap().unwrap().id(), first_id);

        // Out-of-range indices fail with code 3.
        assert_eq!(
            lcs.delete_me(5, &r).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// `activate` flips the active load case; a deleted load case is never
    /// active and its `activate` fails with code 4 (§5.3).
    #[test]
    fn activate_flips_active() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        lcs.add("Second", &r).unwrap();

        {
            let second = &mut lcs.items[1];
            assert!(second.activate(&mut lcs.active).unwrap());
        }
        assert!(lcs.item(1).unwrap().is_active(lcs.active_state()));
        assert!(!lcs.item(0).unwrap().is_active(lcs.active_state()));

        // Delete it: no longer active, and activate fails with code 4.
        lcs.delete_me(1, &r).unwrap();
        let deleted = &mut lcs.items[1];
        assert!(!deleted.is_active(&lcs.active));
        assert_eq!(
            deleted.activate(&mut lcs.active).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }

    /// `clone` copies the load case with its loads and constraints (same
    /// types, entities and suppression states); the copy is not active and gets
    /// a different name (§5.3 `LoadCaseClone`).
    #[test]
    fn clone_copies_items() {
        let (r, face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        // A constraint and an extra load in the source.
        let lc = &mut lcs.items_mut()[0];
        let input = lc
            .constraints()
            .create_fixed_constraint_input(vec![face], None);
        lc.constraints_mut().add(Some(&input), &r).unwrap();
        let lin = lc
            .loads()
            .create_linear_global_load_input(Vector3::new(0.0, 981.0, 0.0))
            .unwrap();
        lc.loads_mut().add(Some(&lin), &r).unwrap();

        let copy_name = lcs.clone(0).unwrap().name().to_string();
        assert_eq!(copy_name, "LoadCase1 (1)");
        assert_eq!(lcs.count(), 2);
        assert_ne!(lcs.item(1).unwrap().id(), lcs.item(0).unwrap().id());
        assert!(
            !lcs.item(1).unwrap().is_active(lcs.active_state()),
            "the copy is not active"
        );
        assert!(
            lcs.item(0).unwrap().is_active(lcs.active_state()),
            "the source stays active"
        );
        // Same counts, same types, same entities, same suppression.
        assert_eq!(
            lcs.item(1).unwrap().constraints().count(),
            lcs.item(0).unwrap().constraints().count()
        );
        assert_eq!(
            lcs.item(1).unwrap().loads().count(),
            lcs.item(0).unwrap().loads().count()
        );
        for i in 0..lcs.item(1).unwrap().loads().count() {
            let src = lcs.item(0).unwrap().loads().item(i).unwrap();
            let cp = lcs.item(1).unwrap().loads().item(i).unwrap();
            assert_eq!(src.kind(), cp.kind());
            assert_eq!(src.entities(), cp.entities());
            assert_eq!(src.is_suppressed(), cp.is_suppressed());
        }
        assert_eq!(
            lcs.item(1).unwrap().constraints().item(0).unwrap().kind(),
            ConstraintTypes::FixedConstraintType
        );
        assert_eq!(
            lcs.item(1)
                .unwrap()
                .constraints()
                .item(0)
                .unwrap()
                .entities(),
            lcs.item(0)
                .unwrap()
                .constraints()
                .item(0)
                .unwrap()
                .entities()
        );
    }

    /// Clone suppression state check: a suppressed load stays suppressed in the
    /// copy (the items keep their suppression state, §5.3).
    #[test]
    fn clone_keeps_suppression() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let lin = lcs
            .item(0)
            .unwrap()
            .loads()
            .create_linear_global_load_input(Vector3::new(0.0, 981.0, 0.0))
            .unwrap();
        lcs.items_mut()[0].loads_mut().add(Some(&lin), &r).unwrap();
        // Suppress the added load (gravity stays at index 0).
        lcs.items_mut()[0].loads_mut().items_mut()[1]
            .set_suppressed(true)
            .unwrap();

        let copy = lcs.clone(0).unwrap();
        let copied = copy.loads().item(1).unwrap();
        assert!(copied.is_suppressed(), "suppression state is copied");
        assert!(
            !copy.is_suppressed(),
            "the copy itself is a fresh load case"
        );
    }

    /// The clone name avoids collisions: with `X` and `X (1)` existing, the
    /// clone of `X` is `X (2)` (§5.3 "gets a different name").
    #[test]
    fn clone_name_avoids_collisions() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        lcs.add("X", &r).unwrap();
        lcs.add("X (1)", &r).unwrap();
        let copy = lcs.clone(1).unwrap();
        assert_eq!(copy.name(), "X (2)");
    }

    /// Types that do not support several load cases (or copying) refuse
    /// `clone` with code 3 (§5.3).
    #[test]
    fn clone_unsupported_type_refused() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::ThermalStudyType);
        lcs.init_default(&r).unwrap();
        assert_eq!(lcs.clone(0).unwrap_err().code(), ErrorCode::BadApiCall);
        // Out-of-range index fails with code 3 too.
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        assert_eq!(lcs.clone(3).unwrap_err().code(), ErrorCode::BadApiCall);
    }

    /// `healthStatus`: a suppressed load case reports `ExcludedHealthStatus`;
    /// otherwise the most severe status among its loads and constraints — an
    /// invalid reference (the body was deleted) outranks everything (§5.3).
    #[test]
    fn health_status_rules() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        // Everything alive: up to date.
        assert_eq!(
            lcs.item(0).unwrap().health_status(&r).unwrap(),
            HealthStatuses::UpToDateHealthStatus
        );
        // Suppressed: excluded whatever its items hold.
        lcs.add("Second", &r).unwrap();
        lcs.set_suppressed(1, true).unwrap();
        assert_eq!(
            lcs.item(1).unwrap().health_status(&r).unwrap(),
            HealthStatuses::ExcludedHealthStatus
        );

        // A constraint whose face body is deleted makes the load case invalid.
        let mut r2 = EntityRegistry::new();
        let body = r2.add_body();
        let face2 = r2.add_face_with_surface(body, FaceSurface::Planar).unwrap();
        let mut lcs2 = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs2.init_default(&r2).unwrap();
        let input = lcs2.items_mut()[0]
            .constraints()
            .create_fixed_constraint_input(vec![face2], None);
        lcs2.items_mut()[0]
            .constraints_mut()
            .add(Some(&input), &r2)
            .unwrap();
        assert_eq!(
            lcs2.item(0).unwrap().health_status(&r2).unwrap(),
            HealthStatuses::UpToDateHealthStatus
        );
        r2.remove_body(body);
        assert_eq!(
            lcs2.item(0).unwrap().health_status(&r2).unwrap(),
            HealthStatuses::InvalidHealthStatus
        );
    }

    /// Group visibility: hiding the load case hides all its items (effective
    /// visibility false); showing it restores each item's own flag, which
    /// hiding never overwrote (§5.3).
    #[test]
    fn group_visibility_restores_item_flags() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        let lc = &mut lcs.items_mut()[0];
        assert!(lc.is_visible());

        // Hide the group: every item's effective visibility is false.
        lc.set_visible(false).unwrap();
        assert!(!lc.is_visible());
        for i in 0..lc.loads().count() {
            assert!(!lc.loads().item(i).unwrap().is_visible_in(lc.is_visible()));
        }

        // Show the group: each item's own flag is restored.
        lc.set_visible(true).unwrap();
        for i in 0..lc.loads().count() {
            assert!(lc.loads().item(i).unwrap().is_visible(), "own flag kept");
        }
    }

    /// A deleted collection (the owning study was deleted, §5.1): every member
    /// fails with code 4.
    #[test]
    fn deleted_collection_code_4() {
        let (r, _face, _edge) = registry_with_body();
        let mut lcs = LoadCases::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        lcs.init_default(&r).unwrap();
        lcs.set_deleted();
        assert_eq!(
            lcs.add("More", &r).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            lcs.item(0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            lcs.active_load_case().unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
    }
}
