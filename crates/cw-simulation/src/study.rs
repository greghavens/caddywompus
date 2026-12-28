//! `Study` and its state (§5.1, §5.2, §5.4–§5.6).
//!
//! A study is the API-visible simulation container: one study type, one name,
//! one load-case collection, settings, and the sub-collections the type
//! enables (point masses, connectors, safety-factor thresholds) plus the ones
//! every study keeps (contacts, local mesh controls, material assignments).
//! The sub-collections are owned by value; the document owns the studies and
//! coordinates activation, cloning and deletion.
//!
//! ## Identity and naming
//!
//! A study's identity is the id the owning document stamps at creation
//! (starting at 1), not its name. Names are display strings only: a study
//! that has never been renamed computes its name on every read from the
//! type's default-name format and its stored name index (§5.1); a renamed
//! study keeps its text. The product's English default texts live in the
//! string tables (§22.5),
//! which are out of scope for the port, so [`DEFAULT_NAME_FORMATS`] is the
//! port's documented fixture: the word for study, the running number, a
//! spaced hyphen and the type label (§4.4), with one `%1%` placeholder each
//! (§22.5).
//!
//! ## Operations that live elsewhere
//!
//! `solve()`, `generateMesh()`, `showResults()` and `exitResults()` are
//! job-coordinating operations; they live in the solve module and the
//! document and operate on this value. `displayMode` is here because it only
//! reads the study's active flag.

use core::task::Waker;

use crate::connectors::Connectors;
use crate::constraints::OwnerId;
use crate::contacts::Contacts;
use crate::enums::{
    ContactTypes, HealthStatuses, PrecheckMessageSeverities, PrecheckStates,
    SolveDetailsMessageSeverities, StudyDisplayModes, StudyMeshStates, StudyResultStates,
    StudyTypes,
};
use crate::error::{ErrorCode, LastError, SimError};
use crate::loadcase::LoadCases;
use crate::materials::MaterialAssignments;
use crate::meshcontrols::LocalMeshControls;
use crate::pointmass::{PointMassInput, PointMasses};
use crate::reference::EntityRegistry;
use crate::results::MeshDb;
use crate::settings::Settings;

/// The default study-name formats (§4.4, §22.5). Each format has one `%1%`
/// placeholder (the running number); a format without `%` is used as the
/// whole name. The English word order is the word for study, the running
/// number, a spaced hyphen and the type label (§4.4); the localized string
/// table is out of scope, so these are the port's fixtures. Generative
/// studies use their own word (the document-wide generative counter key).
const DEFAULT_NAME_FORMATS: &[(StudyTypes, &str)] = &[
    (
        StudyTypes::LinearStaticStressStudyType,
        "Simulation %1% - Static Stress",
    ),
    (
        StudyTypes::ModalFrequenciesStudyType,
        "Simulation %1% - Modal Frequencies",
    ),
    (
        StudyTypes::ElectronicsCoolingStudyType,
        "Simulation %1% - Electronics Cooling",
    ),
    (StudyTypes::ThermalStudyType, "Simulation %1% - Thermal"),
    (
        StudyTypes::ThermalStressStudyType,
        "Simulation %1% - Thermal Stress",
    ),
    (
        StudyTypes::StructuralBucklingStudyType,
        "Simulation %1% - Structural Buckling",
    ),
    (
        StudyTypes::InjectionMoldingStudyType,
        "Simulation %1% - Injection Molding",
    ),
    (StudyTypes::GenerativeStudyType, "Generative %1%"),
    (StudyTypes::UnknownStudyType, "%1%"),
];

/// Builds the default name for `number` (§4.4 add rule 5): the type's format
/// with `%1%` replaced by the running number. A format without `%1%` is used
/// as the whole name.
pub(crate) fn default_name(study_type: StudyTypes, number: u32) -> String {
    let format = DEFAULT_NAME_FORMATS
        .iter()
        .find(|(t, _)| *t == study_type)
        .map(|(_, f)| *f)
        .unwrap_or("%1%");
    format.replace("%1%", &number.to_string())
}

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// A precheck message (§5.5): a severity, a message and suggested
/// resolutions.
#[derive(Debug, Clone, PartialEq)]
pub struct PrecheckMessage {
    severity: PrecheckMessageSeverities,
    rule: String,
    message: String,
    resolutions: Vec<String>,
}

impl PrecheckMessage {
    /// Creates a message.
    pub fn new(
        severity: PrecheckMessageSeverities,
        message: impl Into<String>,
        resolutions: Vec<String>,
    ) -> Self {
        Self {
            severity,
            rule: String::new(),
            message: message.into(),
            resolutions,
        }
    }

    /// A message raised by the pre-check rule `rule` (see
    /// [`crate::precheck::rules`]).
    pub(crate) fn for_rule(
        severity: PrecheckMessageSeverities,
        rule: &str,
        message: String,
    ) -> Self {
        Self {
            severity,
            rule: rule.to_owned(),
            message,
            resolutions: Vec::new(),
        }
    }

    /// The id of the rule that raised the message; empty for messages not
    /// raised by the pre-check.
    #[must_use]
    pub fn rule(&self) -> &str {
        &self.rule
    }

    /// The severity of the message (§5.5: no Unknown member, 0 is real).
    #[must_use]
    pub const fn severity(&self) -> PrecheckMessageSeverities {
        self.severity
    }

    /// The message text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The suggested resolutions (§5.5).
    #[must_use]
    pub fn resolutions(&self) -> &[String] {
        &self.resolutions
    }
}

/// A solve-details message (§5.5): a severity and a message.
#[derive(Debug, Clone, PartialEq)]
pub struct SolveDetailsMessage {
    severity: SolveDetailsMessageSeverities,
    message: String,
}

impl SolveDetailsMessage {
    /// Creates a message.
    pub fn new(severity: SolveDetailsMessageSeverities, message: impl Into<String>) -> Self {
        Self {
            severity,
            message: message.into(),
        }
    }

    /// The severity of the message.
    #[must_use]
    pub const fn severity(&self) -> SolveDetailsMessageSeverities {
        self.severity
    }

    /// The message text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

/// Solve details (§5.5): a timestamp label (locale + time zone display
/// string) and the run's messages in chronological order, at most 1000 per
/// run (the oldest are dropped).
#[derive(Debug, Clone, PartialEq)]
pub struct SolveDetails {
    timestamp_label: String,
    messages: Vec<SolveDetailsMessage>,
}

impl SolveDetails {
    /// The most messages one solve run records (§5.5).
    pub const MAX_MESSAGES: usize = 1000;

    /// Creates details; the oldest messages are dropped beyond
    /// [`Self::MAX_MESSAGES`].
    pub fn new(timestamp_label: impl Into<String>, messages: Vec<SolveDetailsMessage>) -> Self {
        let mut messages = messages;
        if messages.len() > Self::MAX_MESSAGES {
            messages.drain(..messages.len() - Self::MAX_MESSAGES);
        }
        Self {
            timestamp_label: timestamp_label.into(),
            messages,
        }
    }

    /// The display string of the solve time (locale + time zone).
    #[must_use]
    pub fn timestamp_label(&self) -> &str {
        &self.timestamp_label
    }

    /// The messages in chronological order.
    #[must_use]
    pub fn messages(&self) -> &[SolveDetailsMessage] {
        &self.messages
    }
}

/// Safety-factor thresholds (§5.6): a lower and an upper target, written
/// together by `setTargets` with the checks 1.0 ≤ lower ≤ upper ≤ 8.0 before
/// anything is stored.
#[derive(Debug, Clone, PartialEq)]
pub struct SafetyFactorThresholds {
    pub(crate) lower_target: f64,
    pub(crate) upper_target: f64,
}

impl Default for SafetyFactorThresholds {
    /// The defaults a study reports until its first successful `setTargets`:
    /// lower 2.0, upper 4.0.
    fn default() -> Self {
        Self {
            lower_target: 2.0,
            upper_target: 4.0,
        }
    }
}

impl SafetyFactorThresholds {
    /// Creates thresholds; the caller must have checked the range.
    pub const fn new(lower_target: f64, upper_target: f64) -> Self {
        Self {
            lower_target,
            upper_target,
        }
    }

    /// `lowerTarget`.
    #[must_use]
    pub const fn lower_target(&self) -> f64 {
        self.lower_target
    }

    /// `upperTarget`.
    #[must_use]
    pub const fn upper_target(&self) -> f64 {
        self.upper_target
    }

    /// `setTargets(lower, upper)` (§5.6): writes both targets at once after
    /// checking the ordered range 1.0 ≤ lower ≤ upper ≤ 8.0 inclusive.
    /// Returns `false` and writes nothing when the range rejects the
    /// arguments; non-finite arguments fail with code 3 (one message per bad
    /// argument) before the range rule.
    ///
    /// # Errors
    /// Code 3 when either argument is NaN or infinite.
    pub fn set_targets(&mut self, lower: f64, upper: f64) -> Result<bool, SimError> {
        if lower.is_nan() || lower.is_infinite() {
            return Err(bad_api("lower target must be a finite number"));
        }
        if upper.is_nan() || upper.is_infinite() {
            return Err(bad_api("upper target must be a finite number"));
        }
        if !(1.0..=8.0).contains(&lower) || !(1.0..=8.0).contains(&upper) || lower > upper {
            return Err(bad_api(
                "the targets must satisfy 1 <= lower target <= upper target <= 8",
            ));
        }
        self.lower_target = lower;
        self.upper_target = upper;
        Ok(true)
    }
}

/// The state a study carries (§5.1): result state, mesh state, precheck state
/// and snapshot, solve details. Owned by the study.
#[derive(Debug, Clone)]
pub(crate) struct StudyState {
    pub(crate) result_state: StudyResultStates,
    pub(crate) mesh_state: StudyMeshStates,
    pub(crate) precheck_state: PrecheckStates,
    pub(crate) precheck_messages: Vec<PrecheckMessage>,
    pub(crate) solve_details: Option<SolveDetails>,
    /// Number of successful solve runs (§5.2 step: `lastSolveTime` increments
    /// once per successful solve; drives the auto-name suffixes).
    pub(crate) last_solve_time: u64,
}

impl StudyState {
    /// Creates the initial state of a study of the given type (§5.1): no
    /// results yet; `UnknownMeshState` for types without meshing, `NoMeshState`
    /// for the rest.
    pub(crate) fn new(study_type: StudyTypes) -> Self {
        Self {
            result_state: StudyResultStates::NoResultState,
            mesh_state: if supports_meshing(study_type) {
                StudyMeshStates::NoMeshState
            } else {
                StudyMeshStates::UnknownMeshState
            },
            precheck_state: PrecheckStates::UnknownPrecheckState,
            precheck_messages: Vec::new(),
            solve_details: None,
            last_solve_time: 0,
        }
    }
}

/// A study job future (§5.4): meshing or solving. `isComplete` is true once
/// the job has ended (successfully or not); `isSucceeded` is true only when
/// the job ended without errors, false while running.
#[derive(Debug, Clone, Default)]
pub struct StudyFuture {
    complete: bool,
    succeeded: bool,
    progress: i32,
    errors: String,
    warnings: String,
    /// The waiter registered by the last `poll` (the solve module wakes it when
    /// the job ends; §5.4 futures derive `core::Future`).
    waker: Option<Waker>,
}

impl StudyFuture {
    /// Wakes any registered waiter (called on every terminal transition).
    fn wake_waiter(&mut self) {
        if let Some(waker) = self.waker.take() {
            waker.wake();
        }
    }
}

impl StudyFuture {
    /// Creates a running future at zero progress.
    pub fn new() -> Self {
        Self::default()
    }

    /// `isComplete`: whether the job has ended (§5.4).
    #[must_use]
    pub const fn is_complete(&self) -> bool {
        self.complete
    }

    /// `isSucceeded`: whether the job ended without errors (§5.4).
    #[must_use]
    pub const fn is_succeeded(&self) -> bool {
        self.succeeded
    }

    /// `progressPercentage`: the progress percentage 0–100 (§5.4).
    #[must_use]
    pub const fn progress_percentage(&self) -> i32 {
        self.progress
    }

    /// `errors`: the error text; empty while running or when there are no
    /// errors (§5.4).
    #[must_use]
    pub fn errors(&self) -> &str {
        &self.errors
    }

    /// `warnings`: the warning text; empty while running or when there are no
    /// warnings (§5.4).
    #[must_use]
    pub fn warnings(&self) -> &str {
        &self.warnings
    }

    /// `hasErrors`: false while running (§5.4).
    #[must_use]
    pub fn has_errors(&self) -> bool {
        !self.errors.is_empty()
    }

    /// `hasWarnings`: false while running (§5.4).
    #[must_use]
    pub fn has_warnings(&self) -> bool {
        !self.warnings.is_empty()
    }

    /// `cancel()` (§5.4): not undoable. Returns `true` when the cancellation
    /// was requested while the job was still running. A cancelled job ends
    /// `isComplete` true and `isSucceeded` false.
    pub fn cancel(&mut self) -> bool {
        if self.complete {
            return false;
        }
        self.complete = true;
        self.succeeded = false;
        self.wake_waiter();
        true
    }

    /// Finishes the job successfully at the given progress (clamped 0–100).
    /// The solve pipeline (§5.2) drives this hook.
    pub(crate) fn finish_success(&mut self, progress: i32) {
        self.complete = true;
        self.succeeded = true;
        self.progress = progress.clamp(0, 100);
        self.wake_waiter();
    }

    /// Finishes the job with errors. The solve pipeline (§5.2) drives this hook.
    #[allow(dead_code)]
    pub(crate) fn finish_failure(&mut self, errors: impl Into<String>) {
        self.complete = true;
        self.succeeded = false;
        self.errors = errors.into();
        self.wake_waiter();
    }

    /// Finishes the job with warnings. The solve pipeline (§5.2) drives this
    /// hook.
    #[allow(dead_code)] // used by the solve module's tests
    pub(crate) fn finish_with_warnings(&mut self, warnings: impl Into<String>) {
        self.complete = true;
        self.succeeded = false;
        self.warnings = warnings.into();
        self.wake_waiter();
    }
}

/// §5.4: the job futures derive `core::Future`. Polling a running job
/// registers the caller's waker and reports `Pending`; the pipeline wakes the
/// waiter on every terminal transition, so the next poll reports `Ready`.
/// [`StudyFuture`] is `Unpin` (its fields are), so the future can be polled
/// through a plain `Pin<&mut StudyFuture>`.
impl core::future::Future for StudyFuture {
    type Output = ();

    fn poll(
        self: core::pin::Pin<&mut Self>,
        context: &mut core::task::Context<'_>,
    ) -> core::task::Poll<()> {
        let this = self.get_mut();
        if this.complete {
            return core::task::Poll::Ready(());
        }
        this.waker = Some(context.waker().clone());
        core::task::Poll::Pending
    }
}

/// A study (§5.1): the API-visible simulation container.
///
/// The study owns its sub-collections by value. The document owns the studies
/// and coordinates activation, cloning and deletion; the study carries only
/// state and values.
#[derive(Debug)]
pub struct Study {
    pub(crate) id: u64,
    pub(crate) study_type: StudyTypes,
    /// The display (user) name; only meaningful while [`Self::renamed`].
    pub(crate) name: String,
    /// Whether a user name has been stored (§5.1: a never-renamed study
    /// computes its name per read from the type's format and name index).
    pub(crate) renamed: bool,
    /// The stored name index used by the default-name computation.
    pub(crate) name_index: u32,
    pub(crate) active: bool,
    /// The simulation model the study belongs to (§4.4); the document keys
    /// its counters, collision sets and active-study re-pointing on it.
    pub(crate) model: u32,
    pub(crate) state: StudyState,
    pub(crate) load_cases: LoadCases,
    pub(crate) settings: Settings,
    pub(crate) contacts: Contacts,
    pub(crate) point_masses: Option<PointMasses>,
    pub(crate) local_mesh_controls: LocalMeshControls,
    pub(crate) material_assignments: MaterialAssignments,
    pub(crate) safety_factor_thresholds: Option<SafetyFactorThresholds>,
    pub(crate) connectors: Option<Connectors>,
    /// §7.1: the study's result mesh database — one per study result.
    pub(crate) mesh_db: MeshDb,
    pub(crate) deleted: bool,
    /// The transient thermal settings; `Some` exactly on a transient thermal
    /// study ([`crate::transient`]), whose setup is otherwise a thermal
    /// study's.
    pub(crate) transient: Option<crate::transient::ThermalTransientGeneralSettings>,
}

impl Study {
    /// Creates a study with the id the document stamped, and populates it with
    /// the type's defaults (§4.4): one load case, default settings and one
    /// material assignment per model body. `name` is `Some` when the study was
    /// created with an explicit (collision-resolved) name — the study is then
    /// renamed — and `None` for the default name, in which case `name_index`
    /// is the committed running number.
    ///
    /// # Errors
    /// Code 3 when the default load case cannot be created (§4.4 rule 7: the
    /// creation request failed; nothing is returned).
    pub fn new(
        id: u64,
        study_type: StudyTypes,
        name: Option<String>,
        name_index: u32,
        owner: OwnerId,
        model: u32,
        registry: &EntityRegistry,
    ) -> Result<Self, SimError> {
        let mut load_cases = LoadCases::new(owner, model, study_type);
        load_cases.init_default(registry)?;
        let (renamed, name) = match name {
            Some(text) => (true, text),
            None => (false, String::new()),
        };
        Ok(Self {
            id,
            study_type,
            name,
            renamed,
            name_index,
            active: false,
            model,
            state: StudyState::new(study_type),
            settings: Settings::new(study_type),
            contacts: Contacts::new(
                owner,
                model,
                study_type,
                auto_contacts_supported(study_type),
                default_auto_contact_type(),
            ),
            point_masses: supports_point_masses(study_type)
                .then(|| PointMasses::new(owner, model, study_type)),
            local_mesh_controls: LocalMeshControls::new(owner, study_type),
            material_assignments: MaterialAssignments::new(study_type, registry),
            safety_factor_thresholds: safety_factor_thresholds_supported(study_type)
                .then(SafetyFactorThresholds::default),
            connectors: supports_connectors(study_type).then(|| Connectors::new(owner, model)),
            mesh_db: MeshDb::new(),
            load_cases,
            deleted: false,
            transient: None,
        })
    }

    /// §5.1 `clone()` (collection side): the study-side copy performed by
    /// the copy-sim-case request's execute step. `id` is the fresh document id
    /// and `name`/`name_index` carry the clone's collision-resolved naming
    /// (§5.1 cases (a)/(b), resolved by the document): `Some` text marks the
    /// copy renamed, `None` keeps the default-name computation with
    /// `name_index`.
    ///
    /// The copy has the same type, the same number of load cases and material
    /// assignments, and each copied load case keeps the source load case's
    /// name and the same number of loads and constraints (§5.1). Everything
    /// else — settings, contacts, point masses, mesh controls, connectors and
    /// the safety-factor thresholds — starts from the type defaults: the
    /// settled text fixes only the copied members. The copy is never active
    /// (§5.1, simulation studies); the generative copy-active behaviour of
    /// the excluded generative section is not implemented — generative
    /// studies are unreachable through the port's API.
    ///
    /// # Errors
    /// Code 4 for a deleted source study.
    #[allow(dead_code)] // driven by document.rs clone_study (§4)
    pub(crate) fn clone_of(
        source: &Study,
        id: u64,
        owner: OwnerId,
        name: Option<String>,
        name_index: u32,
    ) -> Result<Self, SimError> {
        source.not_deleted()?;
        let mut load_cases = LoadCases::new(owner, source.model, source.study_type);
        load_cases.copy_live_from(&source.load_cases)?;
        let (renamed, name) = match name {
            Some(text) => (true, text),
            None => (false, String::new()),
        };
        Ok(Self {
            id,
            study_type: source.study_type,
            name,
            renamed,
            name_index,
            active: false,
            model: source.model,
            state: StudyState::new(source.study_type),
            settings: Settings::new(source.study_type),
            contacts: Contacts::new(
                owner,
                source.model,
                source.study_type,
                auto_contacts_supported(source.study_type),
                default_auto_contact_type(),
            ),
            point_masses: supports_point_masses(source.study_type)
                .then(|| PointMasses::new(owner, source.model, source.study_type)),
            local_mesh_controls: LocalMeshControls::new(owner, source.study_type),
            material_assignments: source.material_assignments.clone(),
            safety_factor_thresholds: safety_factor_thresholds_supported(source.study_type)
                .then(SafetyFactorThresholds::default),
            connectors: supports_connectors(source.study_type)
                .then(|| Connectors::new(owner, source.model)),
            // A cloned study gets a fresh mesh DB: the clone-support path
            // recreates the per-type setup containers, and results are not
            // part of the setup clone (§5.1 clone; the specification does not
            // cover result carrying — open spec question).
            mesh_db: MeshDb::new(),
            load_cases,
            deleted: false,
            transient: source.transient.clone(),
        })
    }

    /// The stable id of the study inside the document.
    #[must_use]
    pub const fn id(&self) -> u64 {
        self.id
    }

    /// The simulation model the study belongs to (§4.4): the document keys
    /// its naming counters, collision sets and active-study re-pointing on
    /// it. Not an API member of the product's `Study`.
    #[must_use]
    pub const fn model(&self) -> u32 {
        self.model
    }

    /// `type`: the study type (§5.1, §4.4 add rule 4). A transient thermal
    /// study has no API type and reports `UnknownStudyType`.
    #[must_use]
    pub const fn study_type(&self) -> StudyTypes {
        if self.transient.is_some() {
            StudyTypes::UnknownStudyType
        } else {
            self.study_type
        }
    }

    /// The type whose setup rules the study follows: the API type, and the
    /// thermal type for a transient thermal study.
    #[must_use]
    pub const fn setup_type(&self) -> StudyTypes {
        self.study_type
    }

    /// Whether this is a transient thermal study ([`crate::transient`]).
    #[must_use]
    pub const fn is_thermal_transient(&self) -> bool {
        self.transient.is_some()
    }

    /// The transient thermal settings of a transient thermal study.
    #[must_use]
    pub const fn thermal_transient_settings(
        &self,
    ) -> Option<&crate::transient::ThermalTransientGeneralSettings> {
        self.transient.as_ref()
    }

    /// The transient thermal settings of a transient thermal study, for
    /// editing. Changing a setting outdates existing results.
    pub fn thermal_transient_settings_mut(
        &mut self,
    ) -> Option<&mut crate::transient::ThermalTransientGeneralSettings> {
        if self.transient.is_some()
            && self.state.result_state == StudyResultStates::UpToDateResultState
        {
            self.state.result_state = StudyResultStates::OutOfDateResultState;
        }
        self.transient.as_mut()
    }

    /// `name` (§5.1): a never-renamed study computes it on every read from the
    /// type's default-name format and the stored name index; a renamed study
    /// keeps its text.
    pub fn name(&self) -> String {
        if self.renamed {
            self.name.clone()
        } else if self.transient.is_some() {
            crate::transient::DEFAULT_NAME_FORMAT.replace("%1%", &self.name_index.to_string())
        } else {
            default_name(self.study_type, self.name_index)
        }
    }

    /// Whether the study has been renamed (§5.1).
    #[must_use]
    pub const fn is_renamed(&self) -> bool {
        self.renamed
    }

    /// The stored name index (§5.1).
    #[must_use]
    pub const fn name_index(&self) -> u32 {
        self.name_index
    }

    /// Stores the name index (the document writes it for the default name and
    /// for a case-(a) clone).
    #[allow(dead_code)]
    pub(crate) fn set_name_index(&mut self, index: u32) {
        self.name_index = index;
    }

    /// Sets the display name and marks the study renamed (§5.1). The document
    /// resolves collisions and passes the final (possibly suffixed) text.
    ///
    /// # Errors
    /// Code 3 when the name is null or empty; code 4 for a deleted study.
    pub fn set_name(&mut self, name: &str) -> Result<bool, SimError> {
        self.not_deleted()?;
        if name.is_empty() {
            return Err(bad_api("the study name must not be empty"));
        }
        self.name = name.to_string();
        self.renamed = true;
        Ok(true)
    }

    /// `isActive` (§5.1): whether this is the active study of the document.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    /// Sets the active flag (the document activates studies).
    pub fn set_active(&mut self, active: bool) {
        self.active = active;
    }

    /// `loadCases` (§5.1).
    #[must_use]
    pub const fn load_cases(&self) -> &LoadCases {
        &self.load_cases
    }

    /// The load-case collection, mutably.
    pub fn load_cases_mut(&mut self) -> &mut LoadCases {
        &mut self.load_cases
    }

    /// `settings` (§5.1): a **detached copy**. The caller edits it and commits
    /// only the edited fields back with [`Self::commit_settings`].
    #[must_use]
    pub fn settings(&self) -> Settings {
        self.settings.clone()
    }

    /// Commits the edited fields of `copy` into the study's settings (§5.1,
    /// §6.1): only the properties edited on the copy are written, as one undo
    /// step. An unedited copy writes nothing. After the commit the same copy
    /// still holds its values and may be committed again, also to a different
    /// study of the same type.
    ///
    /// # Errors
    /// Code 3 when `copy` was read from a study of a different type, or for a
    /// deleted study.
    pub fn commit_settings(&mut self, copy: &Settings) -> Result<(), SimError> {
        self.not_deleted()?;
        if copy.study_type() != self.settings.study_type() {
            return Err(bad_api(
                "the settings copy is from a study of a different type",
            ));
        }
        copy.commit(&mut self.settings);
        Ok(())
    }

    /// `contacts` (§5.1).
    #[must_use]
    pub const fn contacts(&self) -> &Contacts {
        &self.contacts
    }

    /// The contacts collection, mutably.
    pub fn contacts_mut(&mut self) -> &mut Contacts {
        &mut self.contacts
    }

    /// `pointMasses` (§5.1): null for study types without point masses.
    #[must_use]
    pub const fn point_masses(&self) -> Option<&PointMasses> {
        self.point_masses.as_ref()
    }

    /// The point-masses collection, mutably.
    pub fn point_masses_mut(&mut self) -> Option<&mut PointMasses> {
        self.point_masses.as_mut()
    }

    /// Adds a point mass to the study: the §11.1 gravity side effect needs the
    /// load-case collection at the same time, so the two field borrows are
    /// taken here (the solve module's tests seed point masses through it).
    ///
    /// # Errors
    /// Code 3 when the study type has no point masses, plus whatever
    /// [`PointMasses::add`](crate::pointmass::PointMasses::add) rejects.
    pub fn add_point_mass(
        &mut self,
        input: &PointMassInput,
        registry: &EntityRegistry,
    ) -> Result<(), SimError> {
        let Some(point_masses) = self.point_masses.as_mut() else {
            return Err(bad_api("this study type has no point masses"));
        };
        point_masses.add(Some(input), registry, &mut self.load_cases)?;
        if let Some(m) = point_masses.items_mut().last_mut() {
            m.refresh_with_materials(registry, Some(&self.material_assignments));
        }
        Ok(())
    }

    pub(crate) fn refresh_point_masses(&mut self, registry: &EntityRegistry) {
        if let Some(masses) = self.point_masses.as_mut() {
            for m in masses.items_mut() {
                m.refresh_with_materials(registry, Some(&self.material_assignments));
            }
        }
    }

    /// `localMeshControls` (§5.1): always non-null; creating local mesh
    /// controls is refused on Electronics Cooling and Injection Molding (by
    /// the control factory, not by this collection).
    #[must_use]
    pub const fn local_mesh_controls(&self) -> &LocalMeshControls {
        &self.local_mesh_controls
    }

    /// The local mesh controls collection, mutably.
    pub fn local_mesh_controls_mut(&mut self) -> &mut LocalMeshControls {
        &mut self.local_mesh_controls
    }

    /// `materialAssignments` (§5.1).
    #[must_use]
    pub const fn material_assignments(&self) -> &MaterialAssignments {
        &self.material_assignments
    }

    /// The material assignments, mutably.
    pub fn material_assignments_mut(&mut self) -> &mut MaterialAssignments {
        &mut self.material_assignments
    }

    /// `safetyFactorThresholds` (§5.1, §5.6): non-null only for Linear Static
    /// Stress and only while the modern results viewer is available (the port
    /// has no viewer, so the availability check is the study type); null for
    /// generative studies.
    #[must_use]
    pub const fn safety_factor_thresholds(&self) -> Option<&SafetyFactorThresholds> {
        self.safety_factor_thresholds.as_ref()
    }

    /// The safety-factor thresholds, mutably.
    pub fn safety_factor_thresholds_mut(&mut self) -> Option<&mut SafetyFactorThresholds> {
        self.safety_factor_thresholds.as_mut()
    }

    /// `connectors` (§5.1, §10): non-null only for the structural study types.
    #[must_use]
    pub const fn connectors(&self) -> Option<&Connectors> {
        self.connectors.as_ref()
    }

    /// The connectors collection, mutably.
    pub fn connectors_mut(&mut self) -> Option<&mut Connectors> {
        self.connectors.as_mut()
    }

    /// §7.1: the study's result mesh database — one per study result.
    #[must_use]
    pub const fn mesh_db(&self) -> &MeshDb {
        &self.mesh_db
    }

    /// The study's result mesh database, mutably (§7.1).
    pub fn mesh_db_mut(&mut self) -> &mut MeshDb {
        &mut self.mesh_db
    }

    /// `resultState` (§5.1).
    #[must_use]
    pub const fn result_state(&self) -> StudyResultStates {
        self.state.result_state
    }

    /// Sets the result state (§5.2: the solve pipeline drives it).
    #[allow(dead_code)]
    pub(crate) fn set_result_state(&mut self, state: StudyResultStates) {
        self.state.result_state = state;
    }

    /// `meshState` (§5.1): `UnknownMeshState` for types without meshing.
    #[must_use]
    pub const fn mesh_state(&self) -> StudyMeshStates {
        self.state.mesh_state
    }

    /// Sets the mesh state (§5.2: the meshing pipeline drives it).
    #[allow(dead_code)]
    pub(crate) fn set_mesh_state(&mut self, state: StudyMeshStates) {
        self.state.mesh_state = state;
    }

    /// `precheckState` (§5.5).
    #[must_use]
    pub const fn precheck_state(&self) -> PrecheckStates {
        self.state.precheck_state
    }

    /// `precheckMessages` (§5.1): a snapshot of the current errors and
    /// warnings, not refreshed automatically after the study changes.
    #[must_use]
    pub fn precheck_messages(&self) -> &[PrecheckMessage] {
        &self.state.precheck_messages
    }

    /// `precheckState` as the API reads it (§5.1): the pre-check is evaluated
    /// against the current setup, committed as the new snapshot, and its
    /// state returned.
    pub fn evaluate_precheck_state(&mut self, registry: &EntityRegistry) -> PrecheckStates {
        let (state, messages) = crate::precheck::run_study_precheck(self, registry);
        self.run_precheck(state, messages);
        self.state.precheck_state
    }

    /// `precheckMessages` as the API reads it (§5.1): every read takes a new
    /// snapshot of the current errors and warnings; the snapshot does not
    /// follow later changes until it is read again.
    pub fn evaluate_precheck_messages(&mut self, registry: &EntityRegistry) -> &[PrecheckMessage] {
        let (state, messages) = crate::precheck::run_study_precheck(self, registry);
        self.run_precheck(state, messages);
        &self.state.precheck_messages
    }

    /// Runs the precheck (§5.5) and replaces the snapshot and state.
    pub fn run_precheck(&mut self, state: PrecheckStates, messages: Vec<PrecheckMessage>) {
        self.state.precheck_state = state;
        self.state.precheck_messages = messages;
    }

    /// `solveDetails` (§5.1): details of the latest solve run in this session;
    /// null until a solve has produced them, never persisted. Simulation
    /// studies only.
    #[must_use]
    pub fn solve_details(&self) -> Option<&SolveDetails> {
        self.state.solve_details.as_ref()
    }

    /// `setLastSolveTimeToNow` (§5.2): a successful solve records the
    /// completion time. The port has no clock utility, so the timestamp is the
    /// number of solves recorded (the solve pipeline drives this hook).
    #[allow(dead_code)]
    pub(crate) fn set_last_solve_time_to_now(&mut self) {
        self.state.last_solve_time = self.state.last_solve_time.saturating_add(1);
    }

    /// The timestamp of the last successful solve (§5.2). The port records the
    /// number of successful solves because it has no clock utility.
    #[must_use]
    pub const fn last_solve_time(&self) -> u64 {
        self.state.last_solve_time
    }

    /// Sets the solve details after a solve (§5.2); a new solve replaces the
    /// previous details.
    pub fn set_solve_details(&mut self, details: SolveDetails) {
        self.state.solve_details = Some(details);
    }

    /// Clears the solve details. The solve pipeline (§5.2) drives this hook.
    #[allow(dead_code)]
    pub(crate) fn clear_solve_details(&mut self) {
        self.state.solve_details = None;
    }

    /// `displayMode` (§5.2): requires the study to be the active study of its
    /// model and the results not to be displayed. The port has no view system
    /// and no results viewer, so the setup view is the only mode: an active
    /// study reports `SetupDisplayMode`; an inactive one reports
    /// `UnknownDisplayMode` **and records the last error**.
    ///
    /// # Errors
    /// Code 4 for a deleted study.
    pub fn display_mode(&self, last_error: &mut LastError) -> Result<StudyDisplayModes, SimError> {
        self.not_deleted()?;
        if self.active {
            return Ok(StudyDisplayModes::SetupDisplayMode);
        }
        last_error.record(bad_api("the study is not the active study of its model"));
        Ok(StudyDisplayModes::UnknownDisplayMode)
    }

    /// `isValid` (§5.1): a deleted study reports false.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        !self.deleted
    }

    /// The deleted flag.
    #[must_use]
    pub const fn is_deleted(&self) -> bool {
        self.deleted
    }

    /// Marks the study deleted (§5.1 `deleteMe`). Any call on it or its
    /// children then fails with code 4: the deletion propagates to every
    /// owned collection. The document re-points the active study and clears
    /// the active flag.
    pub fn mark_deleted(&mut self) {
        self.deleted = true;
        self.active = false;
        self.load_cases.set_deleted();
        self.contacts.set_deleted();
        if let Some(point_masses) = self.point_masses.as_mut() {
            point_masses.set_deleted();
        }
        self.local_mesh_controls.set_deleted();
        self.material_assignments.set_deleted();
        if let Some(connectors) = self.connectors.as_mut() {
            connectors.set_deleted();
        }
    }

    fn not_deleted(&self) -> Result<(), SimError> {
        if self.deleted {
            return Err(SimError::new(
                ErrorCode::UnderlyingObjectDeleted,
                "the study has been deleted",
            ));
        }
        Ok(())
    }

    /// The health status of the study (§5.2): the most severe health status
    /// among its live load cases, or `UpToDateHealthStatus` when none is live.
    ///
    /// # Errors
    /// Code 4 for a deleted study; code 3 from the load cases.
    pub fn health_status(&self, registry: &EntityRegistry) -> Result<HealthStatuses, SimError> {
        self.not_deleted()?;
        let mut worst = HealthStatuses::UpToDateHealthStatus;
        for case in self.load_cases.items() {
            if !case.is_valid() {
                continue;
            }
            let status = case.health_status(registry)?;
            if status_severity(status) > status_severity(worst) {
                worst = status;
            }
        }
        Ok(worst)
    }
}

/// The ordering of health statuses (higher is worse), matching the load-case
/// health computation.
fn status_severity(h: HealthStatuses) -> u8 {
    match h {
        HealthStatuses::InvalidHealthStatus => 5,
        HealthStatuses::UnsupportedGeometryHealthStatus => 4,
        HealthStatuses::LostReferenceHealthStatus => 3,
        HealthStatuses::ExcludedHealthStatus => 2,
        HealthStatuses::UpToDateHealthStatus => 1,
        HealthStatuses::UnknownHealthStatus => 0,
    }
}

/// Whether the study type supports meshing (§5.2 `generateMesh`): the five
/// study types the local solver runs, which are the types with a job-file
/// study tag (§6.6). The spec decides this per study type by a per-type
/// hook rather than a fixed list.
pub const fn supports_meshing(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::ThermalStressStudyType
            | StudyTypes::ThermalStudyType
            | StudyTypes::StructuralBucklingStudyType
    )
}

/// Whether the study type has point masses (§5.1): Linear Static Stress,
/// Thermal Stress, Modal Frequencies, Structural Buckling and Generative
/// (manual point masses only); null for every other type.
pub const fn supports_point_masses(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ThermalStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::StructuralBucklingStudyType
            | StudyTypes::GenerativeStudyType
    )
}

/// Whether the study type has connectors (§5.1, §10): Linear Static Stress,
/// Modal Frequencies and Structural Buckling; null for Thermal, Thermal
/// Stress, Shape Optimization, Generative and the other non-structural types.
pub const fn supports_connectors(study_type: StudyTypes) -> bool {
    matches!(
        study_type,
        StudyTypes::LinearStaticStressStudyType
            | StudyTypes::ModalFrequenciesStudyType
            | StudyTypes::StructuralBucklingStudyType
    )
}

/// Whether safety-factor thresholds exist for the study type (§5.1, §5.6):
/// Linear Static Stress only, and the product additionally requires the
/// modern results viewer, which the port does not have.
pub const fn safety_factor_thresholds_supported(study_type: StudyTypes) -> bool {
    matches!(study_type, StudyTypes::LinearStaticStressStudyType)
}

/// Whether the study type supports automatic contacts (§9.1). The spec does
/// not fix the list; the port's fixture is the structural set (open spec
/// question).
pub const fn auto_contacts_supported(study_type: StudyTypes) -> bool {
    supports_meshing(study_type)
}

/// The default automatic-contact type for a new study (§9.1): bonded
/// unless the study's general settings provide a default (open spec question
/// U-12: which study types carry a non-Bonded default).
pub const fn default_auto_contact_type() -> ContactTypes {
    ContactTypes::BondedContactType
}

/// The study-type to server case-type key table (§4.4 add rule 4). The
/// document's add and the persistence layer use it.
#[allow(dead_code)]
pub(crate) const CASE_KEYS: &[(StudyTypes, u32)] = &[
    (StudyTypes::LinearStaticStressStudyType, 1),
    (StudyTypes::ModalFrequenciesStudyType, 2),
    (StudyTypes::ElectronicsCoolingStudyType, 3),
    (StudyTypes::ThermalStudyType, 4),
    (StudyTypes::ThermalStressStudyType, 5),
    (StudyTypes::StructuralBucklingStudyType, 6),
    (StudyTypes::InjectionMoldingStudyType, 7),
    (StudyTypes::GenerativeStudyType, 8),
];

/// Maps a study type to its server case-type key (§4.4 add rule 4). Returns
/// `None` for types outside the table (UnknownStudyType). The document's add
/// uses it.
#[allow(dead_code)]
pub(crate) fn case_key_of(study_type: StudyTypes) -> Option<u32> {
    CASE_KEYS
        .iter()
        .find(|(kind, _)| *kind == study_type)
        .map(|(_, key)| *key)
}

/// Maps a server case-type key back to a study type (§4.4 add rule 4): a key
/// not in the table is `UnknownStudyType`. The persistence layer uses it.
#[allow(dead_code)]
pub(crate) fn study_type_from_key(key: u32) -> StudyTypes {
    CASE_KEYS
        .iter()
        .find(|(_, k)| *k == key)
        .map(|(kind, _)| *kind)
        .unwrap_or(StudyTypes::UnknownStudyType)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reference::EntityRegistry;

    fn owner() -> OwnerId {
        OwnerId(7)
    }

    fn registry_with_bodies(n: usize) -> EntityRegistry {
        let mut r = EntityRegistry::new();
        for _ in 0..n {
            r.add_body();
        }
        r
    }

    fn lss_study(id: u64, registry: &EntityRegistry) -> Study {
        Study::new(
            id,
            StudyTypes::LinearStaticStressStudyType,
            None,
            1,
            owner(),
            0,
            registry,
        )
        .expect("study creation")
    }

    /// The default-name fixture follows §4.4's word order (word for study,
    /// running number, spaced hyphen, type label) with one `%1%` placeholder.
    #[test]
    fn default_name_format() {
        assert_eq!(
            default_name(StudyTypes::LinearStaticStressStudyType, 3),
            "Simulation 3 - Static Stress"
        );
        assert_eq!(
            default_name(StudyTypes::ModalFrequenciesStudyType, 1),
            "Simulation 1 - Modal Frequencies"
        );
        assert_eq!(
            default_name(StudyTypes::GenerativeStudyType, 2),
            "Generative 2"
        );
        // A format without a placeholder is used as the whole name; the
        // Unknown format is just the number.
        assert_eq!(default_name(StudyTypes::UnknownStudyType, 9), "9");
    }

    /// The case-type key table round-trips for every API type (§4.4 rule 4).
    #[test]
    fn case_key_table() {
        assert_eq!(
            case_key_of(StudyTypes::LinearStaticStressStudyType),
            Some(1)
        );
        assert_eq!(
            case_key_of(StudyTypes::ElectronicsCoolingStudyType),
            Some(3)
        );
        assert_eq!(case_key_of(StudyTypes::ThermalStudyType), Some(4));
        assert_eq!(case_key_of(StudyTypes::GenerativeStudyType), Some(8));
        assert_eq!(case_key_of(StudyTypes::UnknownStudyType), None);
        assert_eq!(
            study_type_from_key(1),
            StudyTypes::LinearStaticStressStudyType
        );
        assert_eq!(
            study_type_from_key(3),
            StudyTypes::ElectronicsCoolingStudyType
        );
        assert_eq!(study_type_from_key(8), StudyTypes::GenerativeStudyType);
        // A key outside the table is Unknown.
        assert_eq!(study_type_from_key(0), StudyTypes::UnknownStudyType);
        assert_eq!(study_type_from_key(9), StudyTypes::UnknownStudyType);
    }

    /// A new study is populated with the type's defaults (§4.4): one load
    /// case, one material assignment per model body.
    #[test]
    fn new_study_defaults() {
        let registry = registry_with_bodies(3);
        let mut study = lss_study(1, &registry);
        assert_eq!(study.load_cases().count(), 1);
        assert_eq!(study.material_assignments_mut().count(&registry), 3);
        assert!(!study.is_active());
        assert!(study.is_valid());
        assert_eq!(study.result_state(), StudyResultStates::NoResultState);
        assert_eq!(study.mesh_state(), StudyMeshStates::NoMeshState);
    }

    /// A never-renamed study computes its name from the format and index; a
    /// renamed study keeps its text (§5.1).
    #[test]
    fn name_computed_vs_stored() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);
        assert_eq!(study.name(), "Simulation 1 - Static Stress");
        assert!(!study.is_renamed());
        study.set_name_index(5);
        assert_eq!(study.name(), "Simulation 5 - Static Stress");
        assert!(study.set_name("My Study").expect("rename"));
        assert!(study.is_renamed());
        assert_eq!(study.name(), "My Study");
        // The index no longer affects the name once renamed.
        study.set_name_index(99);
        assert_eq!(study.name(), "My Study");
    }

    /// An empty rename fails with code 3 (§5.1).
    #[test]
    fn empty_rename_fails() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);
        let err = study.set_name("").expect_err("empty name");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
    }

    /// A commit writes only the edited fields as one undo step; an unedited
    /// copy is a no-op; a copy from a different type raises code 3 (§5.1,
    /// SettingsValueSemantics).
    #[test]
    fn settings_commit_semantics() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);
        assert_eq!(
            study
                .settings()
                .general_settings()
                .expect("general")
                .contact_detection_tolerance(),
            0.01
        );

        // Read a detached copy, edit one field, commit it back.
        let mut copy = study.settings();
        copy.general_settings_mut()
            .expect("general")
            .set_contact_detection_tolerance(0.5)
            .expect("set tolerance");
        study.commit_settings(&copy).expect("commit");
        assert_eq!(
            study
                .settings()
                .general_settings()
                .expect("general")
                .contact_detection_tolerance(),
            0.5
        );

        // An unedited copy writes nothing.
        let untouched = study.settings();
        study.commit_settings(&untouched).expect("no-op commit");
        assert_eq!(
            study
                .settings()
                .general_settings()
                .expect("general")
                .contact_detection_tolerance(),
            0.5
        );

        // The same copy still holds its values and can be committed again.
        assert_eq!(
            copy.general_settings()
                .expect("general")
                .contact_detection_tolerance(),
            0.5
        );

        // A copy from a different study type raises code 3.
        let modal = Settings::new(StudyTypes::ModalFrequenciesStudyType);
        let err = study.commit_settings(&modal).expect_err("different type");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
    }

    /// A stale copy read before another copy was committed only writes its own
    /// edited fields, so the other copy's committed values survive (§5.1,
    /// `SettingsValueSemantics`).
    #[test]
    fn stale_copy_only_writes_its_edited_fields() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);

        // Two copies read before either is committed.
        let mut copy1 = study.settings();
        let mut copy2 = study.settings();

        // copy1 edits the general tolerance; copy2 edits a mesh property.
        copy1
            .general_settings_mut()
            .expect("general")
            .set_contact_detection_tolerance(0.5)
            .expect("set tolerance");
        copy2
            .mesh_settings_mut()
            .expect("mesh")
            .set_max_aspect_ratio(15.0)
            .expect("set aspect ratio");

        // Commit copy1, then the (now stale) copy2.
        study.commit_settings(&copy1).expect("commit 1");
        study.commit_settings(&copy2).expect("commit 2");

        // copy1's tolerance survives copy2's commit (copy2's general is clean).
        assert_eq!(
            study
                .settings()
                .general_settings()
                .expect("general")
                .contact_detection_tolerance(),
            0.5
        );
        // copy2's mesh edit is written.
        assert_eq!(
            study
                .settings()
                .mesh_settings()
                .expect("mesh")
                .max_aspect_ratio(),
            15.0
        );
    }

    /// `setTargets` checks the ordered range before writing (§5.6).
    #[test]
    fn safety_factor_thresholds_range() {
        let mut t = SafetyFactorThresholds::default();
        assert_eq!(t.lower_target(), 2.0);
        assert_eq!(t.upper_target(), 4.0);

        // Rejected: lower > upper, out of range — false, nothing written.
        assert_eq!(
            t.set_targets(4.0, 2.0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            t.set_targets(0.5, 4.0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            t.set_targets(2.0, 9.0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(t.lower_target(), 2.0);
        assert_eq!(t.upper_target(), 4.0);

        // Accepted at the boundaries (inclusive).
        assert!(t.set_targets(1.0, 8.0).expect("range"));
        assert_eq!(t.lower_target(), 1.0);
        assert_eq!(t.upper_target(), 8.0);
        assert!(t.set_targets(2.0, 2.0).expect("range"));
        assert_eq!(t.lower_target(), 2.0);
        assert_eq!(t.upper_target(), 2.0);

        // Non-finite arguments fail with code 3 before the range rule.
        let err = t.set_targets(f64::NAN, 3.0).expect_err("nan");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        let err = t.set_targets(3.0, f64::INFINITY).expect_err("inf");
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        // Nothing changed after the failures.
        assert_eq!(t.lower_target(), 2.0);
        assert_eq!(t.upper_target(), 2.0);
    }

    /// Safety-factor thresholds exist only for Linear Static Stress (§5.1).
    #[test]
    fn thresholds_only_for_lss() {
        let registry = registry_with_bodies(0);
        let lss = lss_study(1, &registry);
        assert!(lss.safety_factor_thresholds().is_some());
        let modal = Study::new(
            2,
            StudyTypes::ModalFrequenciesStudyType,
            None,
            1,
            owner(),
            0,
            &registry,
        )
        .expect("study");
        assert!(modal.safety_factor_thresholds().is_none());
    }

    /// Solve details drop the oldest messages beyond 1000 (§5.5).
    #[test]
    fn solve_details_cap() {
        let messages: Vec<SolveDetailsMessage> = (0..1001)
            .map(|i| {
                SolveDetailsMessage::new(
                    SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity,
                    format!("message {i}"),
                )
            })
            .collect();
        let details = SolveDetails::new("now", messages);
        assert_eq!(details.messages().len(), 1000);
        // The oldest (message 0 and 1) were dropped; the newest is kept.
        assert_eq!(
            details.messages().first().expect("msg").message(),
            "message 1"
        );
        assert_eq!(
            details.messages().last().expect("msg").message(),
            "message 1000"
        );
    }

    /// A future reports running state, then cancelled state (§5.4).
    #[test]
    fn future_cancel() {
        let mut f = StudyFuture::new();
        assert!(!f.is_complete());
        assert!(!f.is_succeeded());
        assert!(!f.has_errors());
        assert!(!f.has_warnings());
        assert_eq!(f.progress_percentage(), 0);
        assert!(f.cancel());
        assert!(f.is_complete());
        assert!(!f.is_succeeded());
        // A second cancel does nothing (the job already ended).
        assert!(!f.cancel());
    }

    /// A finished future reports success or its errors (§5.4).
    #[test]
    fn future_finish() {
        let mut ok = StudyFuture::new();
        ok.finish_success(150); // clamped to 100
        assert!(ok.is_complete());
        assert!(ok.is_succeeded());
        assert_eq!(ok.progress_percentage(), 100);

        let mut bad = StudyFuture::new();
        bad.finish_failure("solver crashed");
        assert!(bad.is_complete());
        assert!(!bad.is_succeeded());
        assert!(bad.has_errors());
        assert_eq!(bad.errors(), "solver crashed");

        let mut warn = StudyFuture::new();
        warn.finish_with_warnings("converged slowly");
        assert!(warn.is_complete());
        assert!(!warn.is_succeeded(), "warnings are not success");
        assert!(warn.has_warnings());
        assert!(!warn.has_errors());
        assert_eq!(warn.warnings(), "converged slowly");
    }

    /// `displayMode`: active → Setup; inactive → Unknown + last error; deleted
    /// → code 4 (§5.2).
    #[test]
    fn display_mode() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);
        let mut last_error = LastError::new();

        // Inactive: Unknown + last error recorded.
        let mode = study.display_mode(&mut last_error).expect("mode");
        assert_eq!(mode, StudyDisplayModes::UnknownDisplayMode);
        assert!(last_error.get().is_some());

        // Active: Setup, no new error.
        last_error.clear();
        study.set_active(true);
        let mode = study.display_mode(&mut last_error).expect("mode");
        assert_eq!(mode, StudyDisplayModes::SetupDisplayMode);
        assert!(last_error.get().is_none());

        // Deleted: code 4.
        study.mark_deleted();
        let err = study.display_mode(&mut last_error).expect_err("deleted");
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
    }

    /// A deleted study fails every call with code 4, and `isValid` is false
    /// (§5.1 deleteMe).
    #[test]
    fn deleted_study_fails() {
        let registry = registry_with_bodies(0);
        let mut study = lss_study(1, &registry);
        assert!(study.is_valid());
        study.mark_deleted();
        assert!(!study.is_valid());
        assert!(!study.is_active());
        let err = study.set_name("x").expect_err("deleted");
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
        let err = study.health_status(&registry).expect_err("deleted");
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
    }

    /// The study health status is the most severe among its live load cases
    /// (§5.2). With one healthy default load case it is UpToDate.
    #[test]
    fn health_status_up_to_date() {
        let registry = registry_with_bodies(1);
        let study = lss_study(1, &registry);
        assert_eq!(
            study.health_status(&registry).expect("health"),
            HealthStatuses::UpToDateHealthStatus
        );
    }

    /// Point masses and connectors nullness per study type (§5.1).
    #[test]
    fn optional_collections_per_type() {
        let registry = registry_with_bodies(0);
        let thermal = Study::new(
            1,
            StudyTypes::ThermalStudyType,
            None,
            1,
            owner(),
            0,
            &registry,
        )
        .expect("study");
        // Thermal: no point masses, no connectors.
        assert!(thermal.point_masses().is_none());
        assert!(thermal.connectors().is_none());

        let buckling = Study::new(
            2,
            StudyTypes::StructuralBucklingStudyType,
            None,
            1,
            owner(),
            0,
            &registry,
        )
        .expect("study");
        // Buckling: point masses and connectors.
        assert!(buckling.point_masses().is_some());
        assert!(buckling.connectors().is_some());

        let thermal_stress = Study::new(
            3,
            StudyTypes::ThermalStressStudyType,
            None,
            1,
            owner(),
            0,
            &registry,
        )
        .expect("study");
        // Thermal Stress: point masses but no connectors.
        assert!(thermal_stress.point_masses().is_some());
        assert!(thermal_stress.connectors().is_none());
    }
}
