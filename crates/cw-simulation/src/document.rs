//! The document-level simulation containers (§3, §4): `Document`, `Simulations`,
//! `Studies`, `SimulationModels` and `SimulationModel`.
//!
//! `Simulations` is the document root (created lazily by `Simulations::get`) and
//! owns the studies, the naming counters, the active study/model, the entity
//! registry and the default-units state. The study collections are stateless
//! views over the store: `Simulations::studies` is the document-wide read-only
//! view (§4.1), `SimulationModel::studies` the model-scoped view (§4.3), and the
//! document-coordinating operations (`add`, `activate`, `clone`, `deleteMe`,
//! rename) are collection-side methods that take the store.
//!
//! The port keeps one active study and one active model per document (the
//! reference's §5.1 says "the active study **in its model**"). Models are
//! implicit ids tracked through the registry: the API cannot create simulation
//! models (§4.2), so a model exists as soon as a body belongs to it.

use std::any::Any;
use std::collections::BTreeMap;

use crate::constraints::OwnerId;
use crate::enums::StudyTypes;
use crate::error::{ErrorCode, LastError, NOT_IMPLEMENTED_MESSAGE, SimError};
use crate::localsolve::LocalSolver;
use crate::reference::EntityRegistry;
use crate::study::{Study, case_key_of, default_name};
use crate::units::{SimDefaultUnits, SimUnitsManager, SimUnitsState};

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// A design document: the owner of one lazily created Simulations product
/// (§4.1). The port's document carries nothing else the simulation product
/// needs.
#[derive(Debug, Default)]
pub struct Document {
    simulations: Option<Simulations>,
}

impl Document {
    /// A document without a Simulations product; [`Simulations::get`] creates
    /// the product lazily on first access.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
}

/// The document-level simulation root (§4.1): the studies, the naming
/// counters, the active study and model, the entity registry and the default
/// units.
///
/// The study store keeps deleted studies in place (their API objects report
/// `isValid` false and every call on them or their children fails with code
/// 4); the view methods filter them out.
#[derive(Debug)]
pub struct Simulations {
    /// The identity stamp handed to every created study; the document-level
    /// stamp (the port does not stamp a per-study owner beyond it).
    pub(crate) owner: OwnerId,
    /// The entity registry the studies' material assignments resolve against.
    pub(crate) registry: EntityRegistry,
    /// The studies, in creation order; deleted studies stay in place.
    pub(crate) studies: Vec<Study>,
    /// The next study id; ids start at 1 and increase.
    pub(crate) next_study_id: u64,
    /// The per-model simulation naming counter (§4.4 rule 5): every simulation
    /// type of a model shares the one simulation key, so the map is keyed by
    /// model id alone.
    pub(crate) sim_counters: BTreeMap<u32, u32>,
    /// The document-wide generative counter (§4.4 rule 5: generative studies
    /// share one counter for the whole document). The generative API is out of
    /// scope; the counter exists because persistence round-trips generative
    /// studies (§24.1) and keeps their numbers unchanged.
    // Read and written by the persistence module (§24.1).
    pub(crate) generative_counter: u32,
    /// The active simulation model, if any.
    pub(crate) active_model: Option<u32>,
    /// The active study's id, if any.
    pub(crate) active_study: Option<u64>,
    /// The document's last error; the rule-7 activation failure records here
    /// while still returning the created study.
    pub(crate) last_error: LastError,
    /// The document's default simulation units (§14).
    pub(crate) units: SimUnitsState,
    /// The configured local solver (§6.1): the executable the local solve
    /// pipeline spawns. `None` (the default) makes the solve pipeline fail
    /// with code 3 and change nothing. Session only — not persisted (§24).
    pub(crate) local_solver: Option<LocalSolver>,
}

impl Default for Simulations {
    fn default() -> Self {
        Self {
            owner: OwnerId::default(),
            registry: EntityRegistry::new(),
            studies: Vec::new(),
            next_study_id: 1,
            sim_counters: BTreeMap::new(),
            generative_counter: 0,
            active_model: None,
            active_study: None,
            last_error: LastError::new(),
            units: SimUnitsState::new(),
            local_solver: None,
        }
    }
}

impl Simulations {
    /// A fresh Simulations product.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `get(document)`: returns the document's Simulations product, creating it
    /// when it is missing. The Simulation workspace need not be active, and the
    /// call changes nothing in the UI. A missing `document` argument and an
    /// argument that is not a document each fail with code 3 (two distinct
    /// messages).
    pub fn get(document: Option<&mut dyn Any>) -> Result<&mut Simulations, SimError> {
        let Some(raw) = document else {
            return Err(bad_api("the document argument is missing"));
        };
        let Some(doc) = raw.downcast_mut::<Document>() else {
            return Err(bad_api("the argument is not a document"));
        };
        Ok(doc.simulations.get_or_insert_with(Self::default))
    }

    /// `simulationModels`: the SimulationModels collection (§4.2).
    #[must_use]
    pub const fn simulation_models(&self) -> SimulationModels {
        SimulationModels
    }

    /// `studies`: the document-wide Studies view over every study, simulation
    /// and generative alike. Read-only: [`Studies::add`] through it fails with
    /// code 3.
    #[must_use]
    pub const fn studies(&self) -> Studies {
        Studies {
            scope: StudiesScope::DocumentWide,
        }
    }

    /// `simulationUnitsManager` (§14.2): the units manager over the document's
    /// default simulation units.
    #[must_use]
    pub fn simulation_units_manager(&self) -> SimUnitsManager<'_> {
        SimUnitsManager::new(&self.units)
    }

    /// `simulationDefaultUnits` (get): a detached copy of the document's
    /// default simulation units (§14.1).
    ///
    /// # Errors
    /// Code 3 when the document state is missing (it never is in the port).
    pub fn simulation_default_units(&self) -> Result<SimDefaultUnits, SimError> {
        SimDefaultUnits::read(Some(&self.units))
    }

    /// `simulationDefaultUnits` (set): commits the staged individual units
    /// (§14.1). On commit the active unit system becomes `CustomUnitSystem`
    /// unless the staged choice is identical to the force unit of the system
    /// that is already active.
    pub fn set_simulation_default_units(
        &mut self,
        units: &SimDefaultUnits,
    ) -> Result<(), SimError> {
        units.commit(&mut self.units);
        Ok(())
    }

    /// `localSolver` (get, §6.1): the configured local solver, if any. The
    /// local solve pipeline refuses to run without one (code 3).
    #[must_use]
    pub const fn local_solver(&self) -> Option<&LocalSolver> {
        self.local_solver.as_ref()
    }

    /// Configures the local solver (§6.1): the executable the local solve
    /// pipeline spawns.
    pub fn set_local_solver(&mut self, solver: LocalSolver) {
        self.local_solver = Some(solver);
    }

    /// Clears the configured local solver (§6.1).
    pub fn clear_local_solver(&mut self) {
        self.local_solver = None;
    }

    /// The registry the studies' material assignments resolve against.
    #[allow(dead_code)] // used by the solve, results and localsolve modules
    pub(crate) const fn registry(&self) -> &EntityRegistry {
        &self.registry
    }

    /// The registry, mutably (the solve and results modules seed the registry
    /// with bodies and entities before the studies are created).
    #[allow(dead_code)] // used by the solve module's tests
    pub(crate) const fn registry_mut(&mut self) -> &mut EntityRegistry {
        &mut self.registry
    }

    /// Inserts a study into the store (the solve module's tests create
    /// generative and unknown-type studies, which `Studies::add` refuses;
    /// the persistence module reads studies in from files).
    #[allow(dead_code)] // used by the solve module's tests
    pub(crate) fn push_study(&mut self, study: Study) {
        self.studies.push(study);
    }

    /// The document's last error.
    #[allow(dead_code)] // read by the rule-7 tests and the solve module
    #[must_use]
    pub(crate) const fn last_error(&self) -> &LastError {
        &self.last_error
    }

    /// Records an error as the document's last error (the solve module records
    /// the failures of `solve()` and `generateMesh()`).
    pub(crate) fn record_last_error(&mut self, error: SimError) {
        self.last_error.record(error);
    }

    /// The study at a resolved position (the solve module resolves the index
    /// first with [`Studies::resolve_pos`]).
    pub(crate) fn study_at(&self, pos: usize) -> &Study {
        &self.studies[pos]
    }

    /// The study at a resolved position, mutably (the solve module drives the
    /// result/mesh state and solve-details transitions).
    pub(crate) fn study_at_mut(&mut self, pos: usize) -> &mut Study {
        &mut self.studies[pos]
    }

    /// The live study with an id; deleted studies never resolve (their API
    /// objects fail with code 4).
    pub fn study_by_id(&self, id: u64) -> Option<&Study> {
        self.studies
            .iter()
            .find(|s| s.id() == id && !s.is_deleted())
    }

    /// Borrow a study for editing with the geometry that validates its setup.
    pub fn study_context(&mut self, id: u64) -> Option<(&mut Study, &EntityRegistry)> {
        let study = self
            .studies
            .iter_mut()
            .find(|s| s.id() == id && !s.is_deleted())?;
        Some((study, &self.registry))
    }
    /// The live study with an id, mutably.
    fn study_by_id_mut(&mut self, id: u64) -> Option<&mut Study> {
        self.studies
            .iter_mut()
            .find(|s| s.id() == id && !s.is_deleted())
    }
}

/// The scope of a [`Studies`] view.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StudiesScope {
    /// Every study of the document, simulation and generative alike (§4.1).
    DocumentWide,
    /// The non-generative study types of one model (§4.3).
    Model(u32),
}

/// The studies collection (§4.4): a stateless view over the document's study
/// store. `Simulations::studies` is the document-wide read-only view;
/// [`SimulationModel::studies`] the model-scoped view that can create.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Studies {
    scope: StudiesScope,
}

impl Studies {
    /// The document-wide view (§4.1 `Simulations.studies`).
    #[must_use]
    pub const fn document_wide() -> Self {
        Self {
            scope: StudiesScope::DocumentWide,
        }
    }

    /// The model-scoped view (§4.3 `SimulationModel.studies`).
    pub(crate) const fn model(model: u32) -> Self {
        Self {
            scope: StudiesScope::Model(model),
        }
    }

    /// `count`: the number of live studies in the view's scope.
    #[must_use]
    pub fn count(&self, sims: &Simulations) -> usize {
        sims.studies
            .iter()
            .filter(|s| !s.is_deleted() && self.in_scope(s))
            .count()
    }

    /// `item(index)`: 0-based, in creation order among the live studies of the
    /// scope. Out of range fails with code 3.
    pub fn item<'a>(&self, sims: &'a Simulations, index: usize) -> Result<&'a Study, SimError> {
        let count = self.count(sims);
        self.live_at(index, sims)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: linear search by name in `item` order; returns null
    /// without an error when nothing matches. Unlike the other collections it
    /// has no null-name check (§4.4): with no studies the search never
    /// compares, so any name returns null; as soon as one study is compared the
    /// comparison helper takes the length of the name — a null or empty name is
    /// a native access violation, which the port surfaces as code 3.
    pub fn item_by_name<'a>(
        &self,
        sims: &'a Simulations,
        name: &str,
    ) -> Result<Option<&'a Study>, SimError> {
        let live: Vec<&Study> = sims
            .studies
            .iter()
            .filter(|s| !s.is_deleted() && self.in_scope(s))
            .collect();
        if live.is_empty() {
            return Ok(None);
        }
        if name.is_empty() {
            return Err(bad_api("the name is null or empty"));
        }
        Ok(live.into_iter().find(|s| s.name() == name))
    }

    /// `add(type, name = "")`: creates a study and activates it (§4.4 rules
    /// 1–7, in the order the code checks them).
    ///
    /// # Errors
    /// Code 3 when called on the document-wide view; code 3 for a
    /// `GenerativeStudyType` on a simulation model (rule 2), an
    /// `UnknownStudyType` (rule 3), a type outside the case-type key table
    /// (rule 4), an explicit name that cannot be made unique within 8,192
    /// suffixes (rule 6), or a failing create request (rule 7).
    pub fn add<'a>(
        &mut self,
        study_type: StudyTypes,
        name: &str,
        sims: &'a mut Simulations,
    ) -> Result<&'a mut Study, SimError> {
        // Rule 1: the document-wide view is read-only.
        let model = match self.scope {
            StudiesScope::DocumentWide => {
                return Err(bad_api(
                    "studies can only be added through a model-scoped Studies collection (a SimulationModel's studies or a generative model's studies)",
                ));
            }
            StudiesScope::Model(model) => model,
        };
        // Rule 2: the kind must match the kind of the owning model. The port's
        // model-scoped views are simulation models (generative models are
        // EXCLUDED), so a generative type is the mismatch.
        if study_type == StudyTypes::GenerativeStudyType {
            return Err(bad_api(
                "GenerativeStudyType can only be added on a generative model; use the generative model's studies collection",
            ));
        }
        // Rule 3: UnknownStudyType cannot be created.
        if study_type == StudyTypes::UnknownStudyType {
            return Err(bad_api("UnknownStudyType cannot be created"));
        }
        // Rule 4: the type must map to a server case-type key. The port's enum
        // only holds the eight types of the table, so this cannot fail; kept
        // faithful to the check order.
        case_key_of(study_type)
            .ok_or_else(|| bad_api("the study type is not in the case-type key table"))?;
        // Rules 5 and 6: naming happens before the create request. An empty
        // name takes the counter path (rule 5); an explicit name takes the
        // collision-suffix path (rule 6), which the API layer applies to
        // explicit and default names alike — for a default name the rule-5
        // search has already checked the same model-scoped set, so the pass is
        // a no-op there.
        let (final_name, name_index) = if name.is_empty() {
            let n = next_default_number(study_type, model, sims);
            (None, n)
        } else {
            (Some(resolve_collision(name, model, sims)?), 0)
        };
        // Rule 7: the create request; a failing request fails with code 3 and
        // creates nothing. The counter advance of rule 5 is not rolled back.
        let id = sims.next_study_id;
        sims.next_study_id += 1;
        let study = Study::new(
            id,
            study_type,
            final_name,
            name_index,
            sims.owner,
            model,
            &sims.registry,
        )?;
        finish_add(sims, study, model)
    }

    /// The Simulation workspace's New Study command for a transient thermal
    /// study ([`crate::transient`]), which the API cannot create: the study
    /// is made like [`Self::add`] makes a thermal study (its setup is a
    /// thermal study's), with the default transient settings, and its
    /// default name is `Study N - Transient Thermal` on the model's
    /// simulation counter.
    ///
    /// # Errors
    /// Code 3 on the document-wide view, for an explicit name that cannot be
    /// made unique, or a failing create request.
    pub fn add_thermal_transient<'a>(
        &mut self,
        name: &str,
        sims: &'a mut Simulations,
    ) -> Result<&'a mut Study, SimError> {
        let model = match self.scope {
            StudiesScope::DocumentWide => {
                return Err(bad_api(
                    "studies can only be added through a model-scoped Studies collection (a SimulationModel's studies or a generative model's studies)",
                ));
            }
            StudiesScope::Model(model) => model,
        };
        let (final_name, name_index) = if name.is_empty() {
            let format =
                |n: u32| crate::transient::DEFAULT_NAME_FORMAT.replace("%1%", &n.to_string());
            (None, next_default_number_with(&format, model, sims))
        } else {
            (Some(resolve_collision(name, model, sims)?), 0)
        };
        let id = sims.next_study_id;
        sims.next_study_id += 1;
        let mut study = Study::new(
            id,
            StudyTypes::ThermalStudyType,
            final_name,
            name_index,
            sims.owner,
            model,
            &sims.registry,
        )?;
        study.transient = Some(crate::transient::ThermalTransientGeneralSettings::default());
        finish_add(sims, study, model)
    }

    /// `activate()` (§5.1): makes the study at `index` the active study. The
    /// previously active study reports `isActive` false afterwards, and the
    /// study's owning model becomes the active model (the §4.4 rule-7 side
    /// effect; the port keeps the active study consistent with the active
    /// model).
    ///
    /// # Errors
    /// Code 3 when the index is out of range.
    pub fn activate(&mut self, sims: &mut Simulations, index: usize) -> Result<bool, SimError> {
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        let id = sims.studies[pos].id();
        if let Some(prev) = sims.active_study
            && prev != id
            && let Some(s) = sims.study_by_id_mut(prev)
        {
            s.set_active(false);
        }
        sims.studies[pos].set_active(true);
        sims.active_study = Some(id);
        sims.active_model = Some(sims.studies[pos].model());
        Ok(true)
    }

    /// `clone()` (§5.1): clones the study at `index`; the copy has the same
    /// type, the same number of load cases and material assignments, and each
    /// copied load case keeps the source load case's name and the same number
    /// of loads and constraints. The copy is **not** active and has a
    /// different name from the source.
    ///
    /// Copy naming: (a) a source that was never renamed gets the next number N
    /// of the model's simulation counter, stored as its name index; (b) a
    /// renamed source is renamed to the source name followed by ` (N)`, N
    /// starting at 2. In both cases the candidate is checked against the
    /// display names of **all** studies of the document (wider than [`Self::add`]'s
    /// model-scoped set); on a collision, case (a) commits the next counter
    /// value and case (b) uses N + 1, until a free name is found. Literal `%`
    /// characters are safe: the port formats with `format!`/`replace` only.
    /// The check-pattern derivation of case (a) is not ported; the counter is
    /// advanced directly.
    ///
    /// # Errors
    /// Code 3 only for a study whose type is `UnknownStudyType`; code 4 for a
    /// deleted source (checked by [`Study::clone_of`] — a view can only address
    /// live studies).
    ///
    /// Method-call syntax finds the derived `Clone::clone` first, so the call
    /// goes through UFCS: `Studies::clone(&mut view, &mut sims, index)`.
    pub fn clone<'a>(
        &mut self,
        sims: &'a mut Simulations,
        index: usize,
    ) -> Result<&'a mut Study, SimError> {
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        if sims.studies[pos].study_type() == StudyTypes::UnknownStudyType {
            return Err(bad_api("a study of UnknownStudyType cannot be cloned"));
        }
        let (name, name_index) = {
            let source = &sims.studies[pos];
            let model = source.model();
            if source.is_renamed() {
                // Case (b): "source name (N)" from N = 2; on a collision
                // N += 1; no counter changes.
                let mut n = 2u32;
                let candidate = loop {
                    let c = format!("{} ({n})", source.name());
                    if !document_name_taken(&c, sims) {
                        break c;
                    }
                    n += 1;
                };
                (Some(candidate), 0)
            } else {
                // Case (a): the next number N of the model's simulation counter,
                // stored as the copy's name index; on a collision the next
                // counter value is committed and N += 1. The final N is stored,
                // so the counter equals the number used.
                let mut n = sims.sim_counters.get(&model).copied().unwrap_or(0) + 1;
                while document_name_taken(&default_name(source.study_type(), n), sims) {
                    sims.sim_counters.insert(model, n);
                    n += 1;
                }
                sims.sim_counters.insert(model, n);
                (None, n)
            }
        };
        let id = sims.next_study_id;
        sims.next_study_id += 1;
        let copy = Study::clone_of(&sims.studies[pos], id, sims.owner, name, name_index)?;
        sims.studies.push(copy);
        // The copy is not active (§5.1, simulation studies); the active study
        // and model do not change.
        let last = sims.studies.len() - 1;
        Ok(&mut sims.studies[last])
    }

    /// `deleteMe()` (§5.1): deletes the study at `index`; the study stays in
    /// the store in place and every call on it or its children fails with code
    /// 4. The naming-counter step runs **before** the removal (§4.4 rule 5):
    /// deleting a model's last study erases the whole simulation counter
    /// entry — resetting the counters of every model, because they all share
    /// the one key; otherwise the numbers keep rising and gaps are not
    /// refilled. Deleting the active study re-points the active study to the
    /// model's first live study, or clears it; the active model does not
    /// change.
    ///
    /// # Errors
    /// Code 3 when the index is out of range.
    pub fn delete_me(&mut self, sims: &mut Simulations, index: usize) -> Result<bool, SimError> {
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        let model = sims.studies[pos].model();
        let study_type = sims.studies[pos].study_type();
        let id = sims.studies[pos].id();

        if study_type != StudyTypes::GenerativeStudyType {
            // Per-model simulation key: count the studies of the deleted
            // study's model, including the one being deleted.
            let count = sims
                .studies
                .iter()
                .filter(|s| !s.is_deleted() && s.model() == model)
                .count();
            if count == 1 {
                // The last study of the model: erase the whole per-model
                // counter entry for the simulation key.
                sims.sim_counters.clear();
            }
            // Two or more: nothing; numbers keep rising, gaps are not refilled.
        }
        // Generative: the document-wide key — nothing happens, generative
        // numbers are never reused.

        sims.studies[pos].mark_deleted();

        if sims.active_study == Some(id) {
            match sims
                .studies
                .iter()
                .position(|s| !s.is_deleted() && s.model() == model)
            {
                Some(next) => {
                    sims.studies[next].set_active(true);
                    sims.active_study = Some(sims.studies[next].id());
                }
                None => sims.active_study = None,
            }
        }
        Ok(true)
    }

    /// Renames the study at `index` (§5.1 `name` setter). A null or empty name
    /// fails with code 3. The rename request itself does no collision
    /// handling; the study's own rename slot replaces a colliding name with
    /// the first free `<name> (k)` (k = 1, 2, ...). The port's reading (open
    /// spec question — the reference leaves "all studies of the document, or
    /// only some" to a diff test): the collision set is all live document
    /// studies, the renamed study excluded; the suffix runs are unbounded.
    /// The general-settings name keeps the unsuffixed requested text; the port
    /// does not model it.
    ///
    /// # Errors
    /// Code 3 for a null or empty name or an out-of-range index.
    pub fn rename(
        &mut self,
        sims: &mut Simulations,
        index: usize,
        name: &str,
    ) -> Result<bool, SimError> {
        if name.is_empty() {
            return Err(bad_api("the study name must not be empty"));
        }
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        let id = sims.studies[pos].id();
        let taken = |candidate: &str| {
            sims.studies
                .iter()
                .any(|s| !s.is_deleted() && s.id() != id && s.name() == candidate)
        };
        let mut final_name = name.to_string();
        if taken(&final_name) {
            let mut k = 1u32;
            while taken(&format!("{name} ({k})")) {
                k += 1;
            }
            final_name = format!("{name} ({k})");
        }
        sims.studies[pos].set_name(&final_name)?;
        Ok(true)
    }

    /// Whether the study is inside this view's scope: the document-wide view
    /// sees every study, simulation and generative alike (§4.1); a model view
    /// sees the non-generative study types of that model (§4.3).
    fn in_scope(&self, s: &Study) -> bool {
        match self.scope {
            StudiesScope::DocumentWide => true,
            StudiesScope::Model(model) => {
                s.model() == model && s.study_type() != StudyTypes::GenerativeStudyType
            }
        }
    }

    /// The store position of the study at `index` in the view's live order, or
    /// `None` when the index is out of range.
    pub(crate) fn resolve_pos(&self, index: usize, sims: &Simulations) -> Option<usize> {
        sims.studies
            .iter()
            .enumerate()
            .filter(|(_, s)| !s.is_deleted() && self.in_scope(s))
            .nth(index)
            .map(|(pos, _)| pos)
    }

    /// The live study at `index` in the view's order.
    fn live_at<'a>(&self, index: usize, sims: &'a Simulations) -> Option<&'a Study> {
        self.resolve_pos(index, sims).map(|pos| &sims.studies[pos])
    }

    /// The code-3 error of an out-of-range index, with the view's live count.
    pub(crate) fn out_of_range(&self, index: usize, sims: &Simulations) -> SimError {
        let count = self.count(sims);
        bad_api(format!("index {index} is out of the range 0..{count}"))
    }
}

/// The end of a study creation (§4.4 rule 7 and its follow-up): stores the
/// created study, applies the assembly-model mesh default and, when the
/// document's active model differs, activates it.
fn finish_add(sims: &mut Simulations, study: Study, model: u32) -> Result<&mut Study, SimError> {
    let id = study.id();
    sims.studies.push(study);
    let pos = sims.studies.len() - 1;
    // §6.3: a study created on an assembly model starts with curved mesh
    // elements off; every other model keeps the true default.
    if sims.registry.is_assembly_model(model) {
        sims.studies[pos]
            .settings
            .mesh
            .is_creating_curved_mesh_elements = false;
    }
    // Rule 7 follow-up pair (deactivate-null, activate-new), issued only
    // when the document's active model differs from the new study's model
    // (condition (c); conditions (a) and (b) always hold in the port: the
    // study has no model before the create request and has one after).
    if sims.active_model != Some(model) {
        // The deactivate request fails when the recorded active study no
        // longer resolves to a live study; the created study is still
        // returned, with the code-3 failure recorded as the last error.
        if sims
            .active_study
            .is_some_and(|prev| sims.study_by_id(prev).is_none())
        {
            sims.last_error
                .record(bad_api("the active study of the document no longer exists"));
            return Ok(&mut sims.studies[pos]);
        }
        if let Some(prev) = sims.active_study.take()
            && let Some(s) = sims.study_by_id_mut(prev)
        {
            s.set_active(false);
        }
        sims.active_model = Some(model);
        sims.studies[pos].set_active(true);
        sims.active_study = Some(id);
    }
    // Condition (c) false — the active model already is the new study's
    // model: no follow-up request, the study is created but not active.
    Ok(&mut sims.studies[pos])
}

/// The rule-5 default number for `study_type` on `model` (§4.4 rule 5): the
/// counter starts at the stored value plus 1 (or 1 when nothing is stored);
/// while the formatted default name is in the search set, one increment is
/// committed and the number advances; the final number is stored, so the
/// counter equals the number used.
fn next_default_number(study_type: StudyTypes, model: u32, sims: &mut Simulations) -> u32 {
    next_default_number_with(&|n| default_name(study_type, n), model, sims)
}

/// [`next_default_number`] for any default-name format.
fn next_default_number_with(
    format: &dyn Fn(u32) -> String,
    model: u32,
    sims: &mut Simulations,
) -> u32 {
    let mut n = sims.sim_counters.get(&model).copied().unwrap_or(0) + 1;
    while default_search_taken(&format(n), model, sims) {
        // Commit one increment — at a collision the stored value is `n - 1` —
        // and try n + 1.
        sims.sim_counters.insert(model, n);
        n += 1;
    }
    // The API naming helper advances the counter to the number used.
    sims.sim_counters.insert(model, n);
    n
}

/// The rule-5 search set: the display names of every live study whose model is
/// the target model **or any generative model**. The generative clause is inert
/// for simulation formats (`Generative %1%` never equals
/// `Simulation %1% - <type>`); it is kept because the search also looks at
/// studies already stored in the file (§4.4).
fn default_search_taken(candidate: &str, model: u32, sims: &Simulations) -> bool {
    sims.studies.iter().any(|s| {
        !s.is_deleted()
            && (s.model() == model || s.study_type() == StudyTypes::GenerativeStudyType)
            && s.name() == candidate
    })
}

/// The rule-6 set: the names of all live studies of the target model.
/// Simulation-model studies are checked only against studies of the same model;
/// the generative cross-model clause is EXCLUDED.
fn model_name_taken(candidate: &str, model: u32, sims: &Simulations) -> bool {
    sims.studies
        .iter()
        .any(|s| !s.is_deleted() && s.model() == model && s.name() == candidate)
}

/// Rule 6: resolves a proposed name against the model's set — the name itself
/// when free, otherwise the first free `name (1)` .. `name (8192)`.
fn resolve_collision(name: &str, model: u32, sims: &Simulations) -> Result<String, SimError> {
    if !model_name_taken(name, model, sims) {
        return Ok(name.to_string());
    }
    for k in 1..=8192u32 {
        let candidate = format!("{name} ({k})");
        if !model_name_taken(&candidate, model, sims) {
            return Ok(candidate);
        }
    }
    Err(bad_api("could not derive a unique name"))
}

/// The clone check set: the display names of **all** live studies of the
/// document (§5.1) — wider than [`Studies::add`]'s model-scoped set.
fn document_name_taken(candidate: &str, sims: &Simulations) -> bool {
    sims.studies
        .iter()
        .any(|s| !s.is_deleted() && s.name() == candidate)
}

/// §4.2: the collection of the document's simulation models. The API cannot
/// create simulation models (there is no `add`); each model is an implicit id
/// tracked through the bodies that belong to it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationModels;

impl SimulationModels {
    /// `count`: the number of distinct simulation models of living bodies.
    #[must_use]
    pub fn count(&self, sims: &Simulations) -> usize {
        sims.registry.models().count()
    }

    /// `item(index)`: 0-based; out of range fails with code 3.
    pub fn item(&self, sims: &Simulations, index: usize) -> Result<SimulationModel, SimError> {
        let count = self.count(sims);
        sims.registry
            .models()
            .nth(index)
            .map(SimulationModel::new)
            .ok_or_else(|| bad_api(format!("index {index} is out of the range 0..{count}")))
    }

    /// `itemByName(name)`: declared to return all models with that browser
    /// name (an array). Not implemented — fails with code 5.
    pub fn item_by_name(
        &self,
        _sims: &Simulations,
        _name: &str,
    ) -> Result<Vec<SimulationModel>, SimError> {
        Err(SimError::new(
            ErrorCode::OperationFailed,
            NOT_IMPLEMENTED_MESSAGE,
        ))
    }

    /// `itemById(id)`: declared to return the model with that id, or null. Not
    /// implemented — fails with code 5.
    pub fn item_by_id(
        &self,
        _sims: &Simulations,
        _id: u32,
    ) -> Result<Option<SimulationModel>, SimError> {
        Err(SimError::new(
            ErrorCode::OperationFailed,
            NOT_IMPLEMENTED_MESSAGE,
        ))
    }
}

/// §4.3: a working model inside the Simulation workspace — a stateless view:
/// the model is an implicit id, and the collection is scoped through it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationModel {
    model: u32,
}

impl SimulationModel {
    /// A view of the model id.
    pub(crate) const fn new(model: u32) -> Self {
        Self { model }
    }

    /// The model id.
    #[must_use]
    pub const fn model(&self) -> u32 {
        self.model
    }

    /// `name`: the working component's name. The port does not track working
    /// components, so it reports `Simulation <model>`.
    #[must_use]
    pub fn name(&self) -> String {
        format!("Simulation {}", self.model)
    }

    /// `name` setter: not implemented — fails with code 5.
    pub fn set_name(&self, _name: &str) -> Result<bool, SimError> {
        Err(SimError::new(
            ErrorCode::OperationFailed,
            NOT_IMPLEMENTED_MESSAGE,
        ))
    }

    /// `studies`: the Studies collection scoped to this model (non-generative
    /// study types only).
    #[must_use]
    pub const fn studies(&self) -> Studies {
        Studies::model(self.model)
    }

    /// `isActive`: whether this is the active simulation model.
    #[must_use]
    pub fn is_active(&self, sims: &Simulations) -> bool {
        sims.active_model == Some(self.model)
    }

    /// `activate()`: makes this model active and returns true on success;
    /// activating an already active model does nothing and returns true. The
    /// active study of another model cannot stay active and is deactivated;
    /// the active study record is cleared either way.
    pub fn activate(&self, sims: &mut Simulations) -> bool {
        if sims.active_model == Some(self.model) {
            return true;
        }
        sims.active_model = Some(self.model);
        if let Some(id) = sims.active_study.take()
            && let Some(s) = sims.study_by_id_mut(id)
        {
            s.set_active(false);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{ForceUnits, SimulationUnitSystems};

    /// A Simulations with one body in model 0.
    fn sims_with_body() -> Simulations {
        let mut sims = Simulations::new();
        sims.registry.add_body();
        sims
    }

    /// The model-scoped view of model 0.
    fn model0_view(sims: &Simulations) -> Studies {
        sims.simulation_models().item(sims, 0).unwrap().studies()
    }

    fn lss() -> StudyTypes {
        StudyTypes::LinearStaticStressStudyType
    }

    /// The §25.7 default-naming oracle: a document starts with one study
    /// (number 1), and the seven remaining simulation types created in order
    /// take numbers 2..8 — every simulation type of a model shares the one
    /// simulation key.
    #[test]
    fn default_naming_numbers_run_across_simulation_types() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        let order = [
            lss(),
            lss(),
            StudyTypes::ModalFrequenciesStudyType,
            StudyTypes::ElectronicsCoolingStudyType,
            StudyTypes::ThermalStudyType,
            StudyTypes::ThermalStressStudyType,
            StudyTypes::StructuralBucklingStudyType,
            StudyTypes::InjectionMoldingStudyType,
        ];
        let mut seen = Vec::new();
        for t in order {
            let s = view.add(t, "", &mut sims).unwrap();
            seen.push((s.name(), s.name_index()));
        }
        assert_eq!(
            seen,
            vec![
                ("Simulation 1 - Static Stress".to_string(), 1),
                ("Simulation 2 - Static Stress".to_string(), 2),
                ("Simulation 3 - Modal Frequencies".to_string(), 3),
                ("Simulation 4 - Electronics Cooling".to_string(), 4),
                ("Simulation 5 - Thermal".to_string(), 5),
                ("Simulation 6 - Thermal Stress".to_string(), 6),
                ("Simulation 7 - Structural Buckling".to_string(), 7),
                ("Simulation 8 - Injection Molding".to_string(), 8),
            ]
        );
        // The counter equals the number used.
        assert_eq!(sims.sim_counters.get(&0), Some(&8));
    }

    /// Rule 6: an explicit name takes itself when free, otherwise the first
    /// free `name (1)` .. `name (8192)`. Explicit names never touch the
    /// counter.
    #[test]
    fn explicit_names_take_the_first_free_collision_suffix() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        let first = view.add(lss(), "Box", &mut sims).unwrap();
        assert_eq!(first.name(), "Box");
        let second = view.add(lss(), "Box", &mut sims).unwrap();
        assert_eq!(second.name(), "Box (1)");
        assert!(second.is_renamed());
        assert_eq!(second.name_index(), 0);
        let third = view.add(lss(), "Box", &mut sims).unwrap();
        assert_eq!(third.name(), "Box (2)");
        assert!(sims.sim_counters.is_empty());
    }

    /// The rule-6 set is the target model's own studies only: the same name
    /// on another model is kept.
    #[test]
    fn collision_suffixes_are_model_scoped() {
        let mut sims = sims_with_body();
        sims.registry.add_body_in_model(1);
        let mut v0 = model0_view(&sims);
        v0.add(lss(), "Box", &mut sims).unwrap();
        let mut v1 = sims.simulation_models().item(&sims, 1).unwrap().studies();
        let other = v1.add(lss(), "Box", &mut sims).unwrap();
        assert_eq!(other.name(), "Box");
    }

    /// Rule 6 boundary: with all 8,192 suffixes taken the add fails with
    /// code 3 and creates nothing.
    #[test]
    fn explicit_name_with_all_8192_suffixes_taken_fails() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "X", &mut sims).unwrap();
        for k in 1..=8192u32 {
            view.add(lss(), &format!("X ({k})"), &mut sims).unwrap();
        }
        let err = view.add(lss(), "X", &mut sims).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(sims.studies.len(), 8193);
    }

    /// Rule 7 stale-state path: the recorded active study no longer resolves,
    /// so the deactivate half of the follow-up pair fails; the code-3 failure
    /// is recorded as the last error and the created-but-inactive study is
    /// still returned, with the active record unchanged.
    #[test]
    fn rule7_stale_active_study_records_error_and_returns_inactive_study() {
        let mut sims = sims_with_body();
        sims.registry.add_body_in_model(1);
        let mut v0 = model0_view(&sims);
        let first = v0.add(lss(), "", &mut sims).unwrap();
        let first_id = first.id();
        assert!(first.is_active());
        assert_eq!(sims.active_model, Some(0));
        // Corrupt the record: the active study no longer exists.
        sims.active_study = Some(999);
        let mut v1 = sims.simulation_models().item(&sims, 1).unwrap().studies();
        let created = v1.add(lss(), "", &mut sims).unwrap();
        assert_ne!(created.id(), first_id);
        assert_eq!(created.model(), 1);
        assert!(!created.is_active());
        let last = sims.last_error().get().expect("the failure is recorded");
        assert_eq!(last.code(), ErrorCode::BadApiCall);
        assert_eq!(sims.active_study, Some(999));
        assert_eq!(sims.active_model, Some(0));
    }

    /// §5.1 clone case (a): a never-renamed source's copy takes the next
    /// number of the model's simulation counter (peek + 1) and stores it.
    #[test]
    fn clone_of_default_named_source_uses_the_counter_number() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        let src_id = view.add(lss(), "", &mut sims).unwrap().id();
        let src_lc_count = sims.studies[0].load_cases().count();
        let (copy_name, copy_index, copy_lc) = {
            let copy = Studies::clone(&mut view, &mut sims, 0).unwrap();
            assert_ne!(copy.id(), src_id);
            assert_eq!(copy.study_type(), lss());
            assert!(!copy.is_active());
            assert!(!copy.is_renamed());
            (copy.name(), copy.name_index(), copy.load_cases().count())
        };
        // The source holds number 1; the copy takes 2 and the counter holds 2.
        assert_eq!(copy_name, "Simulation 2 - Static Stress");
        assert_eq!(copy_index, 2);
        assert_eq!(sims.sim_counters.get(&0), Some(&2));
        assert_eq!(copy_lc, src_lc_count);
    }

    /// §5.1 clone case (a) collision: the candidate is checked against ALL
    /// document display names; on a collision the next counter value is
    /// committed and the number advances.
    #[test]
    fn clone_collision_commits_the_next_counter_value() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        let src_id = view.add(lss(), "", &mut sims).unwrap().id();
        // Occupy the copy's candidate name explicitly.
        view.add(lss(), "Simulation 2 - Static Stress", &mut sims)
            .unwrap();
        let copy = Studies::clone(&mut view, &mut sims, 0).unwrap();
        assert_ne!(copy.id(), src_id);
        assert_eq!(copy.name(), "Simulation 3 - Static Stress");
        assert_eq!(copy.name_index(), 3);
        assert_eq!(sims.sim_counters.get(&0), Some(&3));
    }

    /// §5.1 clone case (b): a renamed source's copy is renamed to
    /// `source name (N)`, N starting at 2 and advancing on collision; no
    /// counter changes.
    #[test]
    fn clone_of_renamed_source_appends_suffix_from_two() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "Alpha", &mut sims).unwrap();
        let copy = Studies::clone(&mut view, &mut sims, 0).unwrap();
        assert_eq!(copy.name(), "Alpha (2)");
        assert!(copy.is_renamed());
        assert_eq!(copy.name_index(), 0);
        // A second clone skips the names the first clone took.
        let copy2 = Studies::clone(&mut view, &mut sims, 0).unwrap();
        assert_eq!(copy2.name(), "Alpha (3)");
        assert!(sims.sim_counters.is_empty());
    }

    /// §5.1: cloning an `UnknownStudyType` study fails with code 3.
    #[test]
    fn clone_of_unknown_type_fails_with_code_3() {
        let mut sims = sims_with_body();
        sims.studies.push(
            Study::new(
                1,
                StudyTypes::UnknownStudyType,
                None,
                0,
                OwnerId::default(),
                0,
                &sims.registry,
            )
            .unwrap(),
        );
        let mut view = Studies::document_wide();
        let err = Studies::clone(&mut view, &mut sims, 0).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert_eq!(sims.studies.len(), 1);
    }

    /// §5.1: deleting the active study re-points the active study to the
    /// model's first live study; the active model does not change.
    #[test]
    fn delete_active_study_repoints_to_the_first_live_study() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap(); // id 1, number 1, active
        view.add(lss(), "", &mut sims).unwrap(); // id 2, number 2, not active
        assert!(view.activate(&mut sims, 1).unwrap());
        assert!(sims.studies[1].is_active());
        assert!(view.delete_me(&mut sims, 1).unwrap());
        assert!(sims.studies[1].is_deleted());
        assert!(sims.studies[0].is_active());
        assert_eq!(sims.active_study, Some(1));
        assert_eq!(sims.active_model, Some(0));
    }

    /// Deleting an inactive study keeps the active study and model.
    #[test]
    fn delete_inactive_study_keeps_the_active_study() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap(); // id 1, active
        view.add(lss(), "", &mut sims).unwrap(); // id 2, not active
        assert!(view.delete_me(&mut sims, 1).unwrap());
        assert!(sims.studies[1].is_deleted());
        assert!(sims.studies[0].is_active());
        assert_eq!(sims.active_study, Some(1));
        assert_eq!(view.count(&sims), 1);
    }

    /// A deleted study stays in place, reports invalid, and every call on it
    /// or its children fails with code 4.
    #[test]
    fn deleted_study_children_fail_with_code_4() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap();
        view.add(lss(), "", &mut sims).unwrap();
        view.delete_me(&mut sims, 1).unwrap();
        let deleted = &mut sims.studies[1];
        assert!(deleted.is_deleted());
        assert!(!deleted.is_valid());
        assert_eq!(
            deleted.set_name("nope").unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        assert_eq!(
            deleted.load_cases().item(0).unwrap_err().code(),
            ErrorCode::UnderlyingObjectDeleted
        );
        // The views no longer see the deleted study.
        assert_eq!(view.count(&sims), 1);
    }

    /// §4.4 rule 5 deletion step: with two or more live studies nothing
    /// happens; deleting the model's last study erases the whole per-model
    /// counter entry (they all share the one key); the active study is
    /// cleared when no live study remains.
    #[test]
    fn deleting_the_last_study_erases_the_simulation_counters() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap();
        view.add(lss(), "", &mut sims).unwrap();
        assert_eq!(sims.sim_counters.get(&0), Some(&2));
        assert!(view.delete_me(&mut sims, 1).unwrap());
        assert_eq!(sims.sim_counters.get(&0), Some(&2));
        assert!(view.delete_me(&mut sims, 0).unwrap());
        assert!(sims.sim_counters.is_empty());
        assert!(sims.active_study.is_none());
    }

    /// Deleted numbers keep rising: gaps are not refilled.
    #[test]
    fn deleted_numbers_are_not_refilled() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        for _ in 0..3 {
            view.add(lss(), "", &mut sims).unwrap();
        }
        assert_eq!(sims.sim_counters.get(&0), Some(&3));
        assert!(view.delete_me(&mut sims, 0).unwrap());
        assert_eq!(sims.sim_counters.get(&0), Some(&3));
        let next = view.add(lss(), "", &mut sims).unwrap();
        assert_eq!(next.name_index(), 4);
        assert_eq!(next.name(), "Simulation 4 - Static Stress");
    }

    /// The generative key does nothing on deletion.
    #[test]
    fn deleting_generative_study_leaves_counters_alone() {
        let mut sims = sims_with_body();
        sims.sim_counters.insert(0, 5);
        sims.studies.push(
            Study::new(
                1,
                StudyTypes::GenerativeStudyType,
                None,
                0,
                OwnerId::default(),
                0,
                &sims.registry,
            )
            .unwrap(),
        );
        let mut doc = Studies::document_wide();
        assert!(doc.delete_me(&mut sims, 0).unwrap());
        assert!(sims.studies[0].is_deleted());
        assert_eq!(sims.sim_counters.get(&0), Some(&5));
    }

    /// §4.2: the collection is counted from the models of living bodies, has
    /// no `add`, `item` fails code 3 out of range, and the declared
    /// `itemByName`/`itemById` fail with code 5.
    #[test]
    fn simulation_models_collection() {
        let mut sims = Simulations::new();
        let models = sims.simulation_models();
        assert_eq!(models.count(&sims), 0);
        assert_eq!(
            models.item(&sims, 0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let by_name = models.item_by_name(&sims, "x").unwrap_err();
        assert_eq!(by_name.code(), ErrorCode::OperationFailed);
        assert_eq!(by_name.message(), NOT_IMPLEMENTED_MESSAGE);
        let by_id = models.item_by_id(&sims, 0).unwrap_err();
        assert_eq!(by_id.code(), ErrorCode::OperationFailed);
        assert_eq!(by_id.message(), NOT_IMPLEMENTED_MESSAGE);
        // A model exists as soon as a body belongs to it.
        sims.registry.add_body();
        sims.registry.add_body_in_model(1);
        sims.registry.add_body_in_model(1);
        assert_eq!(models.count(&sims), 2);
        let m0 = models.item(&sims, 0).unwrap();
        assert_eq!(m0.model(), 0);
        assert_eq!(m0.name(), "Simulation 0");
        assert_eq!(
            m0.set_name("other").unwrap_err().code(),
            ErrorCode::OperationFailed
        );
        assert_eq!(
            models.item(&sims, 2).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// §4.3: activating a model makes it active; the active study of another
    /// model cannot stay active and is deactivated; activating the
    /// already-active model is a no-op success.
    #[test]
    fn model_activate_deactivates_cross_model_study() {
        let mut sims = sims_with_body();
        sims.registry.add_body_in_model(1);
        let m0 = sims.simulation_models().item(&sims, 0).unwrap();
        let m1 = sims.simulation_models().item(&sims, 1).unwrap();
        let mut v0 = m0.studies();
        v0.add(lss(), "", &mut sims).unwrap(); // model 0, active
        assert!(m0.is_active(&sims));
        assert!(m1.activate(&mut sims));
        assert!(m1.is_active(&sims));
        assert!(!m0.is_active(&sims));
        assert!(!sims.studies[0].is_active());
        assert!(sims.active_study.is_none());
        assert!(m1.activate(&mut sims));
        assert!(m1.is_active(&sims));
    }

    /// §4.4 `itemByName` edges: with no studies the search never compares,
    /// so any name returns null without an error; with at least one study
    /// the comparison takes the length of the name — an empty name is the
    /// native access violation the port surfaces as code 3. The search is
    /// case-sensitive and in `item` order.
    #[test]
    fn item_by_name_edges() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        assert!(view.item_by_name(&sims, "").unwrap().is_none());
        assert!(view.item_by_name(&sims, "anything").unwrap().is_none());
        view.add(lss(), "Alpha", &mut sims).unwrap();
        assert_eq!(
            view.item_by_name(&sims, "").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(view.item_by_name(&sims, "Alpha").unwrap().is_some());
        assert!(view.item_by_name(&sims, "Beta").unwrap().is_none());
        assert!(view.item_by_name(&sims, "alpha").unwrap().is_none());
    }

    /// §4.3: the model-scoped view sees the non-generative study types only;
    /// the document-wide view (§4.1) sees every study.
    #[test]
    fn model_view_hides_generative_studies() {
        let mut sims = sims_with_body();
        sims.studies.push(
            Study::new(
                1,
                StudyTypes::GenerativeStudyType,
                Some("G".to_string()),
                0,
                OwnerId::default(),
                0,
                &sims.registry,
            )
            .unwrap(),
        );
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap();
        let doc = Studies::document_wide();
        assert_eq!(doc.count(&sims), 2);
        assert_eq!(view.count(&sims), 1);
        assert!(doc.item_by_name(&sims, "G").unwrap().is_some());
        assert!(view.item_by_name(&sims, "G").unwrap().is_none());
        assert_eq!(view.item(&sims, 0).unwrap().study_type(), lss());
    }

    /// §4.4 rules 1–3, in check order: the document-wide view is read-only
    /// (the message names the model-scoped collections), a generative type
    /// cannot be added on a simulation model, and `UnknownStudyType` cannot
    /// be created. Nothing is created on any failure.
    #[test]
    fn add_rules_reject_the_wrong_view_and_types() {
        let mut sims = sims_with_body();
        let mut doc = Studies::document_wide();
        let err = doc.add(lss(), "", &mut sims).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("SimulationModel"));
        assert!(err.message().contains("generative"));
        let mut view = model0_view(&sims);
        assert_eq!(
            view.add(StudyTypes::GenerativeStudyType, "", &mut sims)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            view.add(StudyTypes::UnknownStudyType, "", &mut sims)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(sims.studies.len(), 0);
    }

    /// §4.1 `get`: a missing document argument and a non-document argument
    /// each fail with code 3, with distinct messages; the product is created
    /// lazily and reused on later gets.
    #[test]
    fn get_requires_a_document() {
        let missing = Simulations::get(None::<&mut dyn Any>).unwrap_err();
        assert_eq!(missing.code(), ErrorCode::BadApiCall);
        let mut not_doc = 5u32;
        let wrong = Simulations::get(Some(&mut not_doc as &mut dyn Any)).unwrap_err();
        assert_eq!(wrong.code(), ErrorCode::BadApiCall);
        assert_ne!(missing.message(), wrong.message());
        let mut doc = Document::new();
        {
            let sims = Simulations::get(Some(&mut doc as &mut dyn Any)).unwrap();
            assert_eq!(sims.studies().count(sims), 0);
        }
        // Commit a force unit through the first handle ...
        {
            let sims = Simulations::get(Some(&mut doc as &mut dyn Any)).unwrap();
            let mut staged = SimDefaultUnits::read(Some(&sims.units)).unwrap();
            staged.set_force_unit(ForceUnits::DyneForceUnit).unwrap();
            sims.set_simulation_default_units(&staged).unwrap();
        }
        // ... and see it through a second get: the same product, the
        // committed state visible in the document's units.
        let sims = Simulations::get(Some(&mut doc as &mut dyn Any)).unwrap();
        let state = sims.simulation_units_manager().state();
        assert_eq!(state.active_force_unit(), Some(ForceUnits::DyneForceUnit));
        // Committing a choice different from the active system's force unit
        // switches the active system to Custom (§14.1).
        assert_eq!(state.unit_system(), SimulationUnitSystems::CustomUnitSystem);
        // The detached copy reports the read-only marker while nothing is
        // staged.
        assert_eq!(
            sims.simulation_default_units().unwrap().force_unit(),
            ForceUnits::DefaultForceUnit
        );
    }

    /// §14: a fresh document is Metric SI with the newton as force unit; the
    /// detached copy reports the read-only marker while nothing is staged;
    /// staging the marker units fails with code 3.
    #[test]
    fn default_units_are_metric_with_newton_force() {
        let mut doc = Document::new();
        let sims = Simulations::get(Some(&mut doc as &mut dyn Any)).unwrap();
        assert_eq!(
            sims.simulation_units_manager().state().active_force_unit(),
            Some(ForceUnits::NewtonForceUnit)
        );
        let units = sims.simulation_default_units().unwrap();
        assert_eq!(
            units.unit_system(),
            SimulationUnitSystems::MetricSIUnitSystem
        );
        assert_eq!(units.force_unit(), ForceUnits::DefaultForceUnit);
        let mut staged = SimDefaultUnits::read(Some(&sims.units)).unwrap();
        assert_eq!(
            staged
                .set_force_unit(ForceUnits::DefaultForceUnit)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            staged
                .set_force_unit(ForceUnits::UnknownForceUnit)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    /// §5.1 `name` setter: the rename request does no collision handling, but
    /// the study's own rename slot replaces a colliding name with the first
    /// free `<name> (k)`; the study itself is excluded from the set. Empty
    /// names and out-of-range indices fail with code 3.
    #[test]
    fn rename_suffixes_on_collision() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "Alpha", &mut sims).unwrap();
        view.add(lss(), "Beta", &mut sims).unwrap();
        assert!(view.rename(&mut sims, 1, "Alpha").unwrap());
        assert_eq!(sims.studies[1].name(), "Alpha (1)");
        // The study's own suffix does not block a re-derivation.
        assert!(view.rename(&mut sims, 1, "Alpha").unwrap());
        assert_eq!(sims.studies[1].name(), "Alpha (1)");
        // A free name is kept as-is.
        assert!(view.rename(&mut sims, 1, "Gamma").unwrap());
        assert_eq!(sims.studies[1].name(), "Gamma");
        assert_eq!(
            view.rename(&mut sims, 1, "").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            view.rename(&mut sims, 2, "X").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// §5.1 `activate`: switching studies deactivates the previous one and
    /// moves the active model; a cross-model add runs the rule-7 pair.
    #[test]
    fn activate_switches_study_and_model() {
        let mut sims = sims_with_body();
        sims.registry.add_body_in_model(1);
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap(); // id 1, active
        assert_eq!(
            view.activate(&mut sims, 1).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Cross-model add: the pair deactivates the old study, activates the
        // new one and moves the active model.
        let mut v1 = sims.simulation_models().item(&sims, 1).unwrap().studies();
        let created = v1.add(lss(), "", &mut sims).unwrap();
        let created_active = created.is_active();
        let first_still_active = sims.studies[0].is_active();
        let (active_model, active_study) = (sims.active_model, sims.active_study);
        assert!(!first_still_active);
        assert!(created_active);
        assert_eq!(active_model, Some(1));
        assert_eq!(active_study, Some(2));
        // An explicit activate back on the model-0 study.
        assert!(view.activate(&mut sims, 0).unwrap());
        assert!(sims.studies[0].is_active());
        assert!(!sims.studies[1].is_active());
        assert_eq!(sims.active_model, Some(0));
        assert_eq!(sims.active_study, Some(1));
    }

    /// Rule 7 condition (c): when the document's active model already is the
    /// new study's model, the follow-up pair is not issued — the study is
    /// created but not active (literal reading).
    #[test]
    fn same_model_add_does_not_reactivate() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        view.add(lss(), "", &mut sims).unwrap(); // id 1, active
        let second = view.add(lss(), "", &mut sims).unwrap();
        assert!(!second.is_active());
        assert!(sims.studies[0].is_active());
        assert_eq!(sims.active_study, Some(1));
        assert_eq!(sims.active_model, Some(0));
    }

    /// §6.3: a study created on an assembly model starts with curved mesh
    /// elements off; on a plain model the true default is kept.
    #[test]
    fn assembly_model_resets_curved_mesh_elements() {
        let mut sims = sims_with_body();
        let mut view = model0_view(&sims);
        // Plain model: the default stays true.
        let plain = view.add(lss(), "", &mut sims).unwrap();
        assert!(
            plain
                .settings()
                .mesh_settings()
                .unwrap()
                .is_creating_curved_mesh_elements()
        );
        // Assembly model: creation resets the flag to false.
        sims.registry.mark_model_assembly(0);
        let on_assembly = view.add(lss(), "", &mut sims).unwrap();
        assert!(
            !on_assembly
                .settings()
                .mesh_settings()
                .unwrap()
                .is_creating_curved_mesh_elements()
        );
    }
}
