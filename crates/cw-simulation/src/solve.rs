//! Solving (§5.2, §5.4): `Studies::solve`, `Studies::generate_mesh`, the
//! pre-check evaluation (§22.5) and the solve-cost future.
//!
//! # Local path (S-1/S-17/S-18)
//!
//! The solve target list holds only the local target, so no cloud job is ever
//! submitted. The §5.2 step-4 submission runs the local solve pipeline
//! ([`crate::localsolve`]) when the document has a [`LocalSolver`]: the
//! solve folder, the job XML, the command line, the solver spawn, the
//! progress pipe and the error file drive the study's result/mesh state, the
//! solve details and the last-solve time (§6). Without a configured solver the
//! submission fails with code 3 and the study keeps its state.
//!
//! # Port fixtures
//!
//! * The step-4 rejection text is not fixed by the spec (the real texts come
//!   from the online-status controller and the job organizer, which are out
//!   of scope): the port rejects with "no solver is configured for the local
//!   solve".
//! * The precheck message text is the rule's string id: §22.5 keys every rule
//!   by the string id it reports and the port has no string table, so it
//!   reports the key alone. The resolutions array (§5.5) is left empty — the
//!   spec fixes no suggested actions.
//! * The settled readings of the pipeline — the solve-folder location, the
//!   stage flags, the `/ind:` pipe descriptors, the message severities and the
//!   results attachment — live in [`crate::localsolve`]'s module docs.
//! * `solveCost` (S-19) returns `None` exactly where the original returns
//!   null — a generative study — and otherwise a future completed at once
//!   with a zero cost: the local solve needs no tokens or credits.
//!
//! # Check order (§5.2)
//!
//! `solve()` checks, in order: the study type — every type except the unknown
//! one is accepted; a generative study raises pointing to
//! `GenerativeStudy.generate()` —, the result state (`Unknown` → `Loading` →
//! `Solving` → `UpToDate` → `Failed`, each with its own message; solvable
//! only from `NoResultState`/`OutOfDateResultState`), then it re-evaluates
//! the pre-check and commits it, rejecting a not-ready status (warnings do
//! not block), then the step-4 job submission: no configured solver rejects
//! with code 3, and a configured solver runs the §6 pipeline, whose outcome
//! the returned future reflects. Every rejection is recorded as the
//! document's last error. Solving does not require the study to be active,
//! and `solve()` does not touch the mesh state.
//!
//! `generateMesh()` raises on a generative study and returns null (recorded
//! as the last error) under the §5.2 conditions in order: the study does not
//! support meshing, the mesh is already up to date, meshing is already in
//! progress, any other job is in progress (the port reads this as the result
//! state being `SolvingResultState`), results are loading. Without a
//! configured solver it fails with code 3; with one it runs the §6 pipeline
//! and the returned future reflects its outcome.

use core::task::Waker;

use std::collections::BTreeMap;

use crate::constraints::Constraint;
use crate::document::{Simulations, Studies};
use crate::enums::{
    ConstraintTypes, LoadTypes, PrecheckMessageSeverities, PrecheckStates, StudyMeshStates,
    StudyResultStates, StudyTypes,
};
use crate::error::{ErrorCode, SimError};
use crate::loads::Load;
use crate::reference::EntityRef;
use crate::study::{PrecheckMessage, Study, StudyFuture, supports_meshing, supports_point_masses};

/// The §5.4 job futures: meshing and solving both hand out the study's job
/// future (`core::Future` with `Output = ()`, implemented on [`StudyFuture`]).
pub type SolveFuture = StudyFuture;
pub type MeshFuture = StudyFuture;

/// The step-4 rejection text: the §5.2 step-4 submission without a configured
/// solver fails with code 3 and changes nothing (the spec fixes no text for
/// this path; this is the port's).
const NO_SOLVER_MESSAGE: &str = "no solver is configured for the local solve";

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

impl Studies {
    /// `solve()` (§5.2): solves the study at `index` in this view's order.
    ///
    /// The check order is the §5.2 one (see the module documentation); every
    /// rejection is recorded as the document's last error and returned with
    /// code 3. The step-4 submission runs the local solve pipeline (§6): the
    /// study enters [`StudyResultStates::SolvingResultState`], the solver is
    /// spawned and the returned future reflects the outcome — on success the
    /// study ends [`StudyResultStates::UpToDateResultState`] with the
    /// solver's messages as solve details and the last-solve time recorded,
    /// on failure [`StudyResultStates::FailedResultState`] with the failure
    /// messages. The mesh state is never touched.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index, an unknown study type, a generative
    /// study (raises), a rejecting result state, a not-ready pre-check or a
    /// missing solver configuration; a solver run itself never fails the
    /// call — the failed future carries the outcome.
    pub fn solve(&mut self, sims: &mut Simulations, index: usize) -> Result<SolveFuture, SimError> {
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        // §5.2 step 1: the accepted-type helper accepts every study type
        // except the unknown one. A generative study has its own override
        // whose message points to GenerativeStudy.generate(); the unknown
        // type is refused by the helper.
        match sims.study_at(pos).study_type() {
            StudyTypes::GenerativeStudyType => {
                let error =
                    bad_api("a generative study is solved through GenerativeStudy.generate()");
                sims.record_last_error(error.clone());
                return Err(error);
            }
            StudyTypes::UnknownStudyType => {
                let error = bad_api("this study type cannot be solved");
                sims.record_last_error(error.clone());
                return Err(error);
            }
            _ => {}
        }
        // §5.2 step 2: the result-state rejection, in the spec's order. Only
        // NoResultState and OutOfDateResultState are solvable; the failed case
        // says the study was not modified since the failure.
        let rejection = match sims.study_at(pos).result_state() {
            StudyResultStates::UnknownResultState => {
                Some("the result state is unknown; the study cannot be solved")
            }
            StudyResultStates::LoadingResultState => Some("results are loading for this study"),
            StudyResultStates::SolvingResultState => {
                Some("a solve is already in progress for this study")
            }
            StudyResultStates::UpToDateResultState => Some("the study is up to date"),
            StudyResultStates::FailedResultState => {
                Some("the study was not modified since the failure")
            }
            StudyResultStates::NoResultState | StudyResultStates::OutOfDateResultState => None,
        };
        if let Some(message) = rejection {
            let error = bad_api(message);
            sims.record_last_error(error.clone());
            return Err(error);
        }
        // §5.2 step 3: the pre-check is re-evaluated and committed; a not-ready
        // status is rejected and the result state stays unchanged. Warnings do
        // not block (test StudySolvePrecheckWarnings).
        let (state, messages) = run_study_precheck(sims.study_at(pos));
        sims.study_at_mut(pos).run_precheck(state, messages);
        if sims.study_at(pos).precheck_state() == PrecheckStates::NotReadyToSolvePrecheckState {
            let error = bad_api("the study is not ready to solve");
            sims.record_last_error(error.clone());
            return Err(error);
        }
        // §5.2 step 4 (S-21 included): the local solve pipeline (§6).
        // Without a configured solver the submission fails with code 3 and
        // the study keeps its state. With one, the study enters
        // SolvingResultState and the pipeline runs the solver to a terminal
        // state; the returned future reflects the outcome.
        if sims.local_solver().is_none() {
            let error = bad_api(NO_SOLVER_MESSAGE);
            sims.record_last_error(error.clone());
            return Err(error);
        }
        sims.study_at_mut(pos)
            .set_result_state(StudyResultStates::SolvingResultState);
        Ok(crate::localsolve::run_local_pipeline(sims, pos, false))
    }

    /// `generateMesh()` (§5.2): meshes the study at `index` in this view's
    /// order. Returns `None` under the five null conditions, each recorded as
    /// the document's last error; a generative study raises instead. Without
    /// a configured solver the request fails with code 3. With one, `meshState`
    /// enters [`StudyMeshStates::MeshingMeshState`] and the local solve
    /// pipeline (§6) runs the meshing stages: on success the mesh state ends
    /// [`StudyMeshStates::UpToDateMeshState`], on failure
    /// [`StudyMeshStates::FailedMeshState`]; the returned future reflects the
    /// outcome. The result state and the solve details are not touched.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index, a generative study (raises) or a
    /// missing solver configuration; a meshing run itself never fails the
    /// call — the failed future carries the outcome.
    pub fn generate_mesh(
        &mut self,
        sims: &mut Simulations,
        index: usize,
    ) -> Result<Option<MeshFuture>, SimError> {
        let pos = self
            .resolve_pos(index, sims)
            .ok_or_else(|| self.out_of_range(index, sims))?;
        // §5.2: a generative study raises.
        if sims.study_at(pos).study_type() == StudyTypes::GenerativeStudyType {
            let error = bad_api("a generative study is meshed through GenerativeStudy.generate()");
            sims.record_last_error(error.clone());
            return Err(error);
        }
        // The §5.2 null conditions, in order.
        let reason = if !supports_meshing(sims.study_at(pos).study_type()) {
            Some("the study does not support meshing")
        } else if sims.study_at(pos).mesh_state() == StudyMeshStates::UpToDateMeshState {
            Some("the mesh is already up to date")
        } else if sims.study_at(pos).mesh_state() == StudyMeshStates::MeshingMeshState {
            Some("meshing is already in progress")
        } else if sims.study_at(pos).result_state() == StudyResultStates::SolvingResultState {
            // Port fixture: "any other job is in progress" reads as a solve
            // in progress — the port has no other job kind.
            Some("another job is in progress for this study")
        } else if sims.study_at(pos).result_state() == StudyResultStates::LoadingResultState {
            Some("results are loading for this study")
        } else {
            None
        };
        if let Some(message) = reason {
            let error = bad_api(message);
            sims.record_last_error(error);
            return Ok(None);
        }
        // The §5.2 pipeline (§6): without a configured solver the request
        // fails with code 3. With one, meshState enters MeshingMeshState and
        // the pipeline runs the meshing stages to UpToDateMeshState or
        // FailedMeshState; the returned future reflects the outcome.
        if sims.local_solver().is_none() {
            let error = bad_api(NO_SOLVER_MESSAGE);
            sims.record_last_error(error.clone());
            return Err(error);
        }
        sims.study_at_mut(pos)
            .set_mesh_state(StudyMeshStates::MeshingMeshState);
        Ok(Some(crate::localsolve::run_local_pipeline(sims, pos, true)))
    }
}

// -- the pre-check evaluation (§22.5) ------------------------------------------------

/// Evaluates the study's pre-check and returns the state and the messages
/// (§5.5). A message is keyed by the string id §22.5 lists for the rule; the
/// severity follows the §22.5 table: a rule the table marks as warning-only
/// emits a warning, every other listed rule is an error. The state is
/// `NotReadyToSolvePrecheckState` when any error message fired,
/// `ReadyToSolveWithWarningsPrecheckState` when only warnings fired, and
/// `ReadyToSolvePrecheckState` otherwise.
///
/// The item filter is uniform: every per-item rule counts only items that are
/// live (`is_valid()`) and unsuppressed (`!is_suppressed()`). Study-wide rules
/// walk all load cases including suppressed ones but skip deleted ones;
/// load-case-scoped rules check the active load case only (none → skipped).
fn run_study_precheck(study: &Study) -> (PrecheckStates, Vec<PrecheckMessage>) {
    let mut messages: Vec<PrecheckMessage> = Vec::new();
    match study.study_type() {
        StudyTypes::LinearStaticStressStudyType
        | StudyTypes::ModalFrequenciesStudyType
        | StudyTypes::ThermalStressStudyType
        | StudyTypes::StructuralBucklingStudyType => run_structural_precheck(study, &mut messages),
        StudyTypes::ThermalStudyType => run_thermal_precheck(study, &mut messages),
        StudyTypes::ElectronicsCoolingStudyType => run_ec_precheck(study, &mut messages),
        // The Injection Molding rules are not evaluable on the port's data
        // (§22.5: melt temperature, viscosity, runner system — none of it is
        // modelled); Unknown and Generative studies have no solvable setup
        // rules.
        StudyTypes::InjectionMoldingStudyType
        | StudyTypes::UnknownStudyType
        | StudyTypes::GenerativeStudyType => {}
    }
    let state = if messages
        .iter()
        .any(|m| m.severity() == PrecheckMessageSeverities::ErrorPrecheckMessageSeverity)
    {
        PrecheckStates::NotReadyToSolvePrecheckState
    } else if messages
        .iter()
        .any(|m| m.severity() == PrecheckMessageSeverities::WarningPrecheckMessageSeverity)
    {
        PrecheckStates::ReadyToSolveWithWarningsPrecheckState
    } else {
        PrecheckStates::ReadyToSolvePrecheckState
    };
    (state, messages)
}

/// The structural-type rules (§22.5): a study must define constraints, the
/// active load case must define constraints, every constraint must constrain
/// at least one direction, no load may act entirely on fully-fixed entities,
/// and a point-mass study must keep a gravity load equivalent.
fn run_structural_precheck(study: &Study, messages: &mut Vec<PrecheckMessage>) {
    let active_id = study
        .load_cases()
        .active_load_case()
        .ok()
        .flatten()
        .map(|lc| lc.id());
    // The study-wide walk: every load case that is not deleted, suppressed
    // load cases included; the per-item filter keeps live, unsuppressed items.
    let mut study_constraints: Vec<&Constraint> = Vec::new();
    let mut active_constraints: Vec<&Constraint> = Vec::new();
    let mut active_loads: Vec<&Load> = Vec::new();
    for lc in study.load_cases().items() {
        if !lc.is_valid() {
            continue;
        }
        let is_active = active_id == Some(lc.id());
        for c in lc.constraints().items() {
            if c.is_valid() && !c.is_suppressed() {
                study_constraints.push(c);
                if is_active {
                    active_constraints.push(c);
                }
            }
        }
        if is_active {
            for l in lc.loads().items() {
                if l.is_valid() && !l.is_suppressed() {
                    active_loads.push(l);
                }
            }
        }
    }

    // SimNoStructuralConstraintDefined: no live, unsuppressed constraint in
    // any load case.
    if study_constraints.is_empty() {
        messages.push(error_message("SimNoStructuralConstraintDefined"));
    }
    // SimNoStructuralConstraintInLoadCaseError: no live, unsuppressed
    // constraint in the active load case (skipped while none is active).
    if active_id.is_some() && active_constraints.is_empty() {
        messages.push(error_message("SimNoStructuralConstraintInLoadCaseError"));
    }
    // SimConstraintNoDirectionConstrained: a constraint that constrains no
    // direction. Applied uniformly through the stored masks, so a frictionless
    // constraint (both masks empty) always fires — no exclusion applies.
    for c in &study_constraints {
        if !c.constrained_translations().any() && !c.constrained_rotations().any() {
            messages.push(error_message("SimConstraintNoDirectionConstrained"));
        }
    }
    // SimLoadsOnFixedContraints: a live, unsuppressed load of the active load
    // case acts entirely on fully-fixed entities. The fully-fixed set is
    // built from the active load case's live, unsuppressed constraints: a
    // fixed constraint fully fixes when any translation is constrained; a
    // remote constraint when translations and rotations are all constrained;
    // pin, prescribed-displacement and frictionless never fully fix. The rule
    // fires once per study however many loads qualify.
    let mut fully_fixed: std::collections::BTreeSet<EntityRef> = std::collections::BTreeSet::new();
    for c in &active_constraints {
        let full = match c.kind() {
            ConstraintTypes::FixedConstraintType => c.constrained_translations().any(),
            ConstraintTypes::RemoteConstraintType => {
                c.constrained_translations().any() && c.constrained_rotations().any()
            }
            _ => false,
        };
        if full {
            fully_fixed.extend(c.entities().iter().copied());
        }
    }
    if active_loads
        .iter()
        .any(|l| !l.entities().is_empty() && l.entities().iter().all(|e| fully_fixed.contains(e)))
    {
        messages.push(error_message("SimLoadsOnFixedContraints"));
    }
    // SimNoLoadEquivalent: a point-mass study with live, unsuppressed point
    // masses and no unsuppressed, live gravity load in the active load case.
    if supports_point_masses(study.study_type()) {
        let has_point_mass = study.point_masses().is_some_and(|pms| {
            pms.items()
                .iter()
                .any(|p| p.is_valid() && !p.is_suppressed())
        });
        let has_gravity = active_loads
            .iter()
            .any(|l| l.kind() == LoadTypes::GravityLoadType);
        if has_point_mass && !has_gravity {
            messages.push(error_message("SimNoLoadEquivalent"));
        }
    }
}

/// The thermal rule (§22.5): a thermal study needs at least one live,
/// unsuppressed thermal-kind load study-wide.
fn run_thermal_precheck(study: &Study, messages: &mut Vec<PrecheckMessage>) {
    let mut has_thermal_load = false;
    for lc in study.load_cases().items() {
        if !lc.is_valid() {
            continue;
        }
        for l in lc.loads().items() {
            if !l.is_valid() || l.is_suppressed() {
                continue;
            }
            if matches!(
                l.kind(),
                LoadTypes::AppliedTemperatureLoadType
                    | LoadTypes::ThermalConvectionLoadType
                    | LoadTypes::RadiationLoadType
                    | LoadTypes::ThermalInternalHeatLoadType
                    | LoadTypes::ThermalSurfaceHeatLoadType
            ) {
                has_thermal_load = true;
            }
        }
    }
    if !has_thermal_load {
        messages.push(error_message("SimNoThermalLoad"));
    }
}

/// The electronics-cooling rules (§22.5). The study has exactly one load
/// case; every rule is study-wide. A "heat load" is an internal-heat load
/// only; a fan is a fan-attribute load; a sink is a heat-sink load. Loads are
/// grouped by body id — a multi-body load counts once toward each body its
/// entities reference.
fn run_ec_precheck(study: &Study, messages: &mut Vec<PrecheckMessage>) {
    let mut heat_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut fan_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut sink_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut heat_load_count = 0usize;
    for lc in study.load_cases().items() {
        if !lc.is_valid() {
            continue;
        }
        for l in lc.loads().items() {
            if !l.is_valid() || l.is_suppressed() {
                continue;
            }
            match l.kind() {
                LoadTypes::ThermalInternalHeatLoadType => {
                    // SimInternalHeatAttributeNegative: a heat power that is
                    // set and not positive; an unset power does not fire.
                    if l.heat_power().is_some_and(|p| p <= 0.0) {
                        messages.push(error_message("SimInternalHeatAttributeNegative"));
                    }
                    heat_load_count += 1;
                    for body in distinct_bodies(l) {
                        *heat_counts.entry(body).or_insert(0) += 1;
                    }
                }
                LoadTypes::FanAttributeLoadType => {
                    for body in distinct_bodies(l) {
                        *fan_counts.entry(body).or_insert(0) += 1;
                    }
                }
                LoadTypes::HeatSinkLoadType => {
                    for body in distinct_bodies(l) {
                        *sink_counts.entry(body).or_insert(0) += 1;
                    }
                }
                _ => {}
            }
        }
    }
    // SimNoFDInternalHeatAttribute: the study has no internal-heat load.
    if heat_load_count == 0 {
        messages.push(error_message("SimNoFDInternalHeatAttribute"));
    }
    // The per-body rules, in body-id order; each fires once per offending body.
    for body in heat_counts.keys() {
        let has_fan = fan_counts.get(body).copied().unwrap_or(0) >= 1;
        let has_sink = sink_counts.get(body).copied().unwrap_or(0) >= 1;
        if has_fan || has_sink {
            messages.push(error_message("SimFDHeatLoadAssignedToSamePart"));
        }
    }
    for &count in fan_counts.values() {
        if count >= 2 {
            messages.push(error_message("SimFDMultipleFansAssignedToSamePart"));
        }
    }
    for &count in sink_counts.values() {
        if count >= 2 {
            messages.push(error_message("SimFDMultipleHeatSinksAssignedToSamePart"));
        }
    }
    // The only warning the §22.5 table marks: more than one heat load on one
    // body (the overlapping temperature loads keep one and warn family).
    for &count in heat_counts.values() {
        if count >= 2 {
            messages.push(warning_message("SimFDMultipleAttributesAssignedToSamePart"));
        }
    }
}

/// The distinct body ids a load's entities reference, in first-reference
/// order; a multi-body load counts once toward each of them.
fn distinct_bodies(load: &Load) -> Vec<u32> {
    let mut bodies: Vec<u32> = Vec::new();
    for e in load.entities() {
        if !bodies.contains(&e.body) {
            bodies.push(e.body);
        }
    }
    bodies
}

/// An error message keyed by the rule's string id (§22.5).
fn error_message(key: &str) -> PrecheckMessage {
    PrecheckMessage::new(
        PrecheckMessageSeverities::ErrorPrecheckMessageSeverity,
        key,
        Vec::new(),
    )
}

/// A warning message keyed by the rule's string id (§22.5).
fn warning_message(key: &str) -> PrecheckMessage {
    PrecheckMessage::new(
        PrecheckMessageSeverities::WarningPrecheckMessageSeverity,
        key,
        Vec::new(),
    )
}

// -- the cost future (§5.4) -----------------------------------------------------------

/// A solve-cost future (§5.4): the token or cloud-credit price of solving.
/// The port's local solve needs no tokens or credits, so the lookup completes
/// at once with a zero cost (S-19); the cloud price lookup is out of scope.
#[derive(Debug, Clone)]
pub struct CostFuture {
    complete: bool,
    succeeded: bool,
    /// The price, meaningful only once succeeded; −1 otherwise.
    cost: i32,
    /// The waiter registered by the last `poll` (the pipeline wakes it when
    /// the lookup ends).
    waker: Option<Waker>,
}

impl CostFuture {
    /// A running lookup at cost −1 (§5.4: the cost is −1 while the lookup is
    /// running).
    #[must_use]
    pub fn new() -> Self {
        Self {
            complete: false,
            succeeded: false,
            cost: -1,
            waker: None,
        }
    }

    /// Wakes any registered waiter (called on every terminal transition).
    fn wake_waiter(&mut self) {
        if let Some(waker) = self.waker.take() {
            waker.wake();
        }
    }

    /// `isComplete`: whether the lookup has ended (§5.4).
    #[must_use]
    pub const fn is_complete(&self) -> bool {
        self.complete
    }

    /// `isSucceeded`: whether the lookup ended without errors (§5.4).
    #[must_use]
    pub const fn is_succeeded(&self) -> bool {
        self.succeeded
    }

    /// `cost`: the token or cloud-credit price; −1 while the lookup is running
    /// and whenever `isSucceeded` is false (§5.4).
    #[must_use]
    pub const fn cost(&self) -> i32 {
        if self.succeeded { self.cost } else { -1 }
    }

    /// `cancel()`: best effort (§5.4). Returns true if the cancellation took
    /// effect — only while the lookup is running — in which case the future
    /// completes with `isSucceeded` false and cost −1; false if the lookup had
    /// already finished, and it does nothing when the future is already
    /// complete.
    pub fn cancel(&mut self) -> bool {
        if self.complete {
            return false;
        }
        self.complete = true;
        self.succeeded = false;
        self.cost = -1;
        self.wake_waiter();
        true
    }

    /// Completes the lookup successfully at `cost` (the solve pipeline).
    pub(crate) fn finish_success(&mut self, cost: i32) {
        self.complete = true;
        self.succeeded = true;
        self.cost = cost;
        self.wake_waiter();
    }
}

impl Default for CostFuture {
    fn default() -> Self {
        Self::new()
    }
}

impl core::future::Future for CostFuture {
    type Output = i32;

    fn poll(
        self: core::pin::Pin<&mut Self>,
        context: &mut core::task::Context<'_>,
    ) -> core::task::Poll<i32> {
        let this = self.get_mut();
        if this.complete {
            return core::task::Poll::Ready(this.cost());
        }
        this.waker = Some(context.waker().clone());
        core::task::Poll::Pending
    }
}

impl Study {
    /// `solveCost()` (§5.1, S-19): `None` exactly where the original returns
    /// null — a generative study — and otherwise a future that completes at
    /// once with a zero cost: the port's local solve needs no tokens or cloud
    /// credits. There is no deleted check: the cost of a deleted study is
    /// still computable.
    #[must_use]
    pub fn solve_cost(&self) -> Option<CostFuture> {
        if self.study_type() == StudyTypes::GenerativeStudyType {
            return None;
        }
        let mut future = CostFuture::new();
        future.finish_success(0);
        Some(future)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::OwnerId;
    use crate::enums::SolveDetailsMessageSeverities;
    use crate::loads::VectorDefinition;
    use crate::localsolve::LocalSolver;
    use crate::pointmass::PointMasses;
    use crate::reference::{EntityKind, EntityRegistry, FaceSurface};
    use crate::values::AxisMaskDefinition;
    use std::path::{Path, PathBuf};

    fn owner() -> OwnerId {
        OwnerId(7)
    }

    /// A registry with one body (model 0) carrying a planar face, a
    /// cylindrical face and a vertex.
    fn registry_with_face() -> (EntityRegistry, EntityRef, EntityRef, EntityRef) {
        let mut r = EntityRegistry::new();
        let body = r.add_body();
        let face = r
            .add_face_with_surface(body, FaceSurface::Planar)
            .expect("planar face");
        let cyl = r
            .add_face_with_surface(body, FaceSurface::Cylindrical)
            .expect("cylindrical face");
        let vertex = r.add_entity(body, EntityKind::Vertex).expect("vertex");
        (r, face, cyl, vertex)
    }

    /// A second body (model 0) with one planar face, for the multi-body EC
    /// fixtures.
    fn add_second_body(r: &mut EntityRegistry) -> EntityRef {
        let body = r.add_body();
        r.add_face_with_surface(body, FaceSurface::Planar)
            .expect("second body's face")
    }

    fn study_of_type(study_type: StudyTypes, registry: &EntityRegistry) -> Study {
        Study::new(1, study_type, None, 1, owner(), 0, registry).expect("study creation")
    }

    fn lss(registry: &EntityRegistry) -> Study {
        study_of_type(StudyTypes::LinearStaticStressStudyType, registry)
    }

    /// Adds a fixed constraint on `face` to the study's default load case.
    fn add_fixed(study: &mut Study, registry: &EntityRegistry, face: EntityRef) {
        let cs = study.load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_fixed_constraint_input(vec![face], None);
        cs.add(Some(&input), registry).expect("fixed constraint");
    }

    /// The keys the pre-check produced, in order.
    fn keys(messages: &[PrecheckMessage]) -> Vec<&str> {
        messages.iter().map(|m| m.message()).collect()
    }

    fn severities(messages: &[PrecheckMessage]) -> Vec<PrecheckMessageSeverities> {
        messages.iter().map(|m| m.severity()).collect()
    }

    // -- the structural pre-check rules ----------------------------------------------

    /// A fresh static-stress study has no constraints: the study-wide rule and
    /// the active-load-case rule both fire, and the state is not ready (§22.5).
    #[test]
    fn precheck_fresh_lss_has_no_constraints() {
        let (r, _face, _cyl, _vertex) = registry_with_face();
        let study = lss(&r);
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(
            keys(&messages),
            [
                "SimNoStructuralConstraintDefined",
                "SimNoStructuralConstraintInLoadCaseError"
            ]
        );
        assert_eq!(
            severities(&messages),
            [
                PrecheckMessageSeverities::ErrorPrecheckMessageSeverity,
                PrecheckMessageSeverities::ErrorPrecheckMessageSeverity
            ]
        );
    }

    /// One live, unsuppressed fixed constraint in the active load case clears
    /// both constraint rules; the default gravity load has no entities, so no
    /// load rule fires either.
    #[test]
    fn precheck_fixed_constraint_clears_structural_rules() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = lss(&r);
        add_fixed(&mut study, &r, face);
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::ReadyToSolvePrecheckState);
        assert!(messages.is_empty(), "unexpected: {messages:?}");
    }

    /// A suppressed or deleted constraint does not count toward the rules.
    #[test]
    fn precheck_suppressed_constraint_does_not_count() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = lss(&r);
        add_fixed(&mut study, &r, face);
        let cs = study.load_cases_mut().items_mut()[0].constraints_mut();
        let index = cs.count();
        cs.items_mut()[0].set_suppressed(true).unwrap();
        assert_eq!(cs.count(), index);
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(
            keys(&messages),
            [
                "SimNoStructuralConstraintDefined",
                "SimNoStructuralConstraintInLoadCaseError"
            ]
        );
    }

    /// Study-wide rules walk suppressed load cases too, but the load-case rule
    /// checks the active load case only: a constraint only in a suppressed load
    /// case clears the study-wide rule and not the load-case rule.
    #[test]
    fn precheck_suppressed_load_case_still_walked() {
        let (mut r, _face, _cyl, _vertex) = registry_with_face();
        let face2 = add_second_body(&mut r);
        let mut study = study_of_type(StudyTypes::LinearStaticStressStudyType, &r);
        // A second load case, suppressed, holding the only constraint.
        study.load_cases_mut().add("Second", &r).expect("add lc");
        let cs = study.load_cases_mut().items_mut()[1].constraints_mut();
        let input = cs.create_fixed_constraint_input(vec![face2], None);
        cs.add(Some(&input), &r).expect("constraint in second lc");
        assert!(study.load_cases_mut().set_suppressed(1, true).unwrap());
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(
            keys(&messages),
            ["SimNoStructuralConstraintInLoadCaseError"]
        );
    }

    /// The no-direction rule fires per constraint whose stored masks are both
    /// empty: a frictionless constraint (both masks empty) always fires, and a
    /// fixed constraint with an explicit all-empty mask fires too; two
    /// frictionless constraints give two messages.
    #[test]
    fn precheck_no_direction_constrained() {
        let (r, face, cyl, _vertex) = registry_with_face();
        let mut study = lss(&r);
        // A frictionless constraint on the cylindrical face: both masks empty.
        {
            let cs = study.load_cases_mut().items_mut()[0].constraints_mut();
            let input = cs.create_frictionless_constraint_input(vec![cyl]);
            cs.add(Some(&input), &r).expect("frictionless");
        }
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimConstraintNoDirectionConstrained"]);
        // A second frictionless constraint: one more message (per constraint).
        {
            let cs = study.load_cases_mut().items_mut()[0].constraints_mut();
            let input = cs.create_frictionless_constraint_input(vec![cyl]);
            cs.add(Some(&input), &r).expect("second frictionless");
        }
        let (_state, messages) = run_study_precheck(&study);
        assert_eq!(
            keys(&messages),
            [
                "SimConstraintNoDirectionConstrained",
                "SimConstraintNoDirectionConstrained"
            ]
        );
        // A fixed constraint with an explicit all-empty translation mask also
        // fires; the default (null → all axes) does not.
        let mut study2 = lss(&r);
        add_fixed(&mut study2, &r, face);
        let (_s, m) = run_study_precheck(&study2);
        assert!(m.is_empty(), "default fixed mask does not fire: {m:?}");
        let mut study3 = lss(&r);
        let cs = study3.load_cases_mut().items_mut()[0].constraints_mut();
        let empty = AxisMaskDefinition::create(false, false, false);
        let input = cs.create_fixed_constraint_input(vec![face], Some(empty));
        cs.add(Some(&input), &r).expect("fixed with empty mask");
        let (_s, m) = run_study_precheck(&study3);
        assert_eq!(keys(&m), ["SimConstraintNoDirectionConstrained"]);
    }

    /// A load acting entirely on fully-fixed entities fires the
    /// loads-on-fixed-constraints rule once per study however many loads
    /// qualify; a load with one unfixed entity does not fire; a suppressed
    /// constraint removes its entities from the fully-fixed set.
    #[test]
    fn precheck_loads_on_fully_fixed_entities() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = lss(&r);
        add_fixed(&mut study, &r, face);
        // Two pressure loads on the fully-fixed face: one message only.
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        let p1 = loads
            .create_pressure_load_input(vec![face], 1.0)
            .expect("pressure input");
        loads.add(Some(&p1), &r).expect("pressure 1");
        let p2 = loads
            .create_pressure_load_input(vec![face], 2.0)
            .expect("pressure input");
        loads.add(Some(&p2), &r).expect("pressure 2");
        let (_state, messages) = run_study_precheck(&study);
        assert_eq!(
            keys(&messages),
            ["SimLoadsOnFixedContraints"],
            "one message per study, not per load"
        );
        // Suppressing the constraint empties the fully-fixed set: the loads
        // rule stops firing, but the suppressed constraint no longer counts
        // toward the constraint rules either, so the two no-constraint rules
        // take its place.
        study.load_cases_mut().items_mut()[0]
            .constraints_mut()
            .items_mut()[0]
            .set_suppressed(true)
            .unwrap();
        let (_state, messages) = run_study_precheck(&study);
        assert_eq!(
            keys(&messages),
            [
                "SimNoStructuralConstraintDefined",
                "SimNoStructuralConstraintInLoadCaseError"
            ],
            "the suppressed constraint no longer counts"
        );
    }

    /// A load with one entity outside the fully-fixed set does not fire; the
    /// gravity load (no entities) never fires.
    #[test]
    fn precheck_load_not_entirely_fixed() {
        let (mut r, face, _cyl, _vertex) = registry_with_face();
        let face2 = add_second_body(&mut r);
        let mut study = lss(&r);
        add_fixed(&mut study, &r, face);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        // A load on the fixed face and a free face: not entirely fixed.
        let mixed = loads
            .create_pressure_load_input(vec![face, face2], 1.0)
            .expect("mixed input");
        loads.add(Some(&mixed), &r).expect("mixed load");
        let (_state, messages) = run_study_precheck(&study);
        assert!(
            messages.is_empty(),
            "mixed entities do not fire: {messages:?}"
        );
    }

    /// A remote constraint fully fixes only when translations and rotations
    /// are both constrained; a point-mass study without a gravity load fires
    /// the no-load-equivalent rule.
    #[test]
    fn precheck_remote_fully_fixed_and_no_load_equivalent() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = lss(&r);
        // Remote with explicit translations and rotations: fully fixed.
        let cs = study.load_cases_mut().items_mut()[0].constraints_mut();
        let all = AxisMaskDefinition::create(true, true, true);
        let none = AxisMaskDefinition::create(false, false, false);
        let input = cs.create_remote_constraint_input(vec![face], Some(all), Some(none), None);
        cs.add(Some(&input), &r).expect("remote");
        // The remote fixes translations only → not fully fixed → the loads rule
        // does not fire for a load on it... (rotations empty here, so the
        // constraint's rotations mask is empty → the direction rule does not
        // fire either because translations are constrained.)
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        let p = loads
            .create_pressure_load_input(vec![face], 1.0)
            .expect("pressure input");
        loads.add(Some(&p), &r).expect("pressure");
        let (_state, messages) = run_study_precheck(&study);
        assert!(
            messages.is_empty(),
            "remote without full rotations does not fully fix: {messages:?}"
        );
        // Now the no-load-equivalent rule: a point mass with the gravity load
        // suppressed. The point mass is added first — adding one unsuppresses
        // the active gravity load (§11.1 side effect).
        let pm = PointMasses::new(owner(), 0, StudyTypes::LinearStaticStressStudyType);
        let input = pm
            .create_manual_point_mass_input(vec![face], 1.0)
            .expect("manual input");
        study.add_point_mass(&input, &r).expect("point mass");
        let (_state, messages) = run_study_precheck(&study);
        assert!(messages.is_empty(), "gravity still active: {messages:?}");
        // Suppress the gravity load; the rule fires.
        let gravity = study.load_cases_mut().items_mut()[0]
            .loads_mut()
            .items_mut()
            .iter_mut()
            .find(|l| l.kind() == LoadTypes::GravityLoadType)
            .expect("default gravity load");
        gravity.set_suppressed(true).unwrap();
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimNoLoadEquivalent"]);
    }

    // -- the thermal pre-check rule ---------------------------------------------------

    /// A thermal study needs at least one live, unsuppressed thermal load; the
    /// structural rules do not apply to it.
    #[test]
    fn precheck_thermal_needs_a_thermal_load() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = study_of_type(StudyTypes::ThermalStudyType, &r);
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimNoThermalLoad"]);
        // An applied temperature load on the face clears it.
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_applied_temperature_load_input(vec![face], 300.0)
            .expect("temperature input");
        loads.add(Some(&input), &r).expect("applied temperature");
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::ReadyToSolvePrecheckState);
        assert!(messages.is_empty(), "unexpected: {messages:?}");
        // Suppressing the thermal load brings the rule back.
        study.load_cases_mut().items_mut()[0]
            .loads_mut()
            .items_mut()[0]
            .set_suppressed(true)
            .unwrap();
        let (state, _messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
    }

    // -- the electronics-cooling rules -------------------------------------------------

    /// A fresh electronics-cooling study has no internal-heat load.
    #[test]
    fn precheck_ec_needs_internal_heat() {
        let (r, _face, _cyl, _vertex) = registry_with_face();
        let study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimNoFDInternalHeatAttribute"]);
    }

    /// One positive-power internal-heat load clears the EC rules.
    #[test]
    fn precheck_ec_single_heat_load_is_ready() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_thermal_internal_heat_load_input(vec![face], 100.0, false)
            .expect("internal heat input");
        loads.add(Some(&input), &r).expect("internal heat");
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::ReadyToSolvePrecheckState);
        assert!(messages.is_empty(), "unexpected: {messages:?}");
    }

    /// A non-positive heat power fires SimInternalHeatAttributeNegative; an
    /// unset power does not (the factory always sets one, so the rule is
    /// exercised through the stored value).
    #[test]
    fn precheck_ec_negative_heat_power() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        let input = loads
            .create_thermal_internal_heat_load_input(vec![face], -5.0, false)
            .expect("internal heat input");
        loads.add(Some(&input), &r).expect("internal heat");
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimInternalHeatAttributeNegative"]);
    }

    /// Two fans on one body fire the multiple-fans rule; with a heat load on a
    /// different body the other per-body rules stay clear.
    #[test]
    fn precheck_ec_multiple_fans_same_body() {
        let (mut r, face, _cyl, _vertex) = registry_with_face();
        let face2 = add_second_body(&mut r);
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        // A heat load on the second body keeps the no-internal-heat rule clear.
        let heat = loads
            .create_thermal_internal_heat_load_input(vec![face2], 100.0, false)
            .expect("internal heat input");
        loads.add(Some(&heat), &r).expect("internal heat");
        // Two fans on the first body.
        for _ in 0..2 {
            let flow = VectorDefinition::create_by_magnitude(100.0, None).expect("flow definition");
            let fan = loads
                .create_fan_attribute_input(vec![face], flow)
                .expect("fan input");
            loads.add(Some(&fan), &r).expect("fan");
        }
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(keys(&messages), ["SimFDMultipleFansAssignedToSamePart"]);
    }

    /// A body with a heat load and a fan (or a sink) fires the
    /// heat-load-on-same-part rule; two sinks on one body fire the
    /// multiple-sinks rule.
    #[test]
    fn precheck_ec_heat_with_fan_and_multiple_sinks() {
        let (mut r, face, _cyl, _vertex) = registry_with_face();
        let face2 = add_second_body(&mut r);
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        // Heat + fan on the first body.
        let heat = loads
            .create_thermal_internal_heat_load_input(vec![face], 100.0, false)
            .expect("internal heat input");
        loads.add(Some(&heat), &r).expect("internal heat");
        let flow = VectorDefinition::create_by_magnitude(100.0, None).expect("flow definition");
        let fan = loads
            .create_fan_attribute_input(vec![face], flow)
            .expect("fan input");
        loads.add(Some(&fan), &r).expect("fan");
        // A heat load on the second body (keeps the rule body-scoped) and two
        // sinks on it.
        let heat2 = loads
            .create_thermal_internal_heat_load_input(vec![face2], 100.0, false)
            .expect("internal heat input");
        loads.add(Some(&heat2), &r).expect("internal heat 2");
        for _ in 0..2 {
            let sink = loads
                .create_heat_sink_input(vec![face2])
                .expect("sink input");
            loads.add(Some(&sink), &r).expect("sink");
        }
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::NotReadyToSolvePrecheckState);
        assert_eq!(
            keys(&messages),
            [
                "SimFDHeatLoadAssignedToSamePart",
                "SimFDHeatLoadAssignedToSamePart",
                "SimFDMultipleHeatSinksAssignedToSamePart"
            ],
            "one heat-load-on-same-part message per offending body"
        );
    }

    /// Two heat loads on one body are a warning (the overlapping temperature
    /// loads keep one and warn family), not an error: the state is
    /// ready-with-warnings, which step 3 of `solve()` would not reject (the
    /// product test behind it is StudySolvePrecheckWarnings).
    #[test]
    fn precheck_ec_multiple_heat_loads_warn() {
        let (r, face, _cyl, _vertex) = registry_with_face();
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        for _ in 0..2 {
            let input = loads
                .create_thermal_internal_heat_load_input(vec![face], 100.0, false)
                .expect("internal heat input");
            loads.add(Some(&input), &r).expect("internal heat");
        }
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::ReadyToSolveWithWarningsPrecheckState);
        assert_eq!(
            keys(&messages),
            ["SimFDMultipleAttributesAssignedToSamePart"]
        );
        assert_eq!(
            severities(&messages),
            [PrecheckMessageSeverities::WarningPrecheckMessageSeverity]
        );
    }

    /// A multi-body load counts once toward each body its entities reference.
    #[test]
    fn precheck_ec_multi_body_load_counts_per_body() {
        let (mut r, face, _cyl, _vertex) = registry_with_face();
        let face2 = add_second_body(&mut r);
        let mut study = study_of_type(StudyTypes::ElectronicsCoolingStudyType, &r);
        let loads = study.load_cases_mut().items_mut()[0].loads_mut();
        // One heat load referencing both bodies: one heat load per body, no
        // multiple-attributes warning.
        let input = loads
            .create_thermal_internal_heat_load_input(vec![face, face2], 100.0, false)
            .expect("internal heat input");
        loads.add(Some(&input), &r).expect("internal heat");
        let (state, messages) = run_study_precheck(&study);
        assert_eq!(state, PrecheckStates::ReadyToSolvePrecheckState);
        assert!(messages.is_empty(), "unexpected: {messages:?}");
    }

    // -- the solve pipeline -------------------------------------------------------------

    /// A Simulations with one body (model 0) and one planar face.
    fn sim_fixture() -> (Simulations, EntityRef) {
        let mut sims = Simulations::new();
        let body = sims.registry_mut().add_body();
        let face = sims
            .registry_mut()
            .add_face_with_surface(body, FaceSurface::Planar)
            .expect("planar face");
        (sims, face)
    }

    /// Adds a static-stress study to model 0 and seeds a fixed constraint on
    /// `face` so the pre-check passes. Returns the study's store position.
    fn sims_with_solvable_study(sims: &mut Simulations, face: EntityRef) -> usize {
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", sims)
            .expect("add study");
        let reg = sims.registry().clone();
        let cs = sims.study_at_mut(0).load_cases_mut().items_mut()[0].constraints_mut();
        let input = cs.create_fixed_constraint_input(vec![face], None);
        cs.add(Some(&input), &reg).expect("fixed constraint");
        0
    }

    /// A solvable static-stress study passes the type, result-state and
    /// pre-check gates — the pre-check runs and is committed as ready — and
    /// then the §5.2 step-4 job submission rejects it: code 3, recorded as
    /// the last error, and the study keeps its state (no result-state
    /// transition, no solve details, no last-solve time; the mesh state is
    /// untouched too).
    #[test]
    fn solve_fails_without_a_solver() {
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        let initial_mesh = sims.study_at(pos).mesh_state();
        let error = Studies::model(0).solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), NO_SOLVER_MESSAGE);
        let last = sims.last_error().get().expect("last error recorded");
        assert_eq!(last.code(), ErrorCode::BadApiCall);
        assert_eq!(last.message(), NO_SOLVER_MESSAGE);
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::NoResultState);
        assert_eq!(study.mesh_state(), initial_mesh, "solve does not mesh");
        assert_eq!(study.last_solve_time(), 0);
        assert!(study.solve_details().is_none());
        // The pre-check ran and was committed: the study was ready.
        assert_eq!(
            study.precheck_state(),
            PrecheckStates::ReadyToSolvePrecheckState
        );
    }

    /// Every rejecting result state is rejected in the §5.2 order, each with
    /// its own message, and the result state stays unchanged.
    #[test]
    fn solve_rejects_every_state() {
        let cases = [
            (
                StudyResultStates::UnknownResultState,
                "the result state is unknown; the study cannot be solved",
            ),
            (
                StudyResultStates::LoadingResultState,
                "results are loading for this study",
            ),
            (
                StudyResultStates::SolvingResultState,
                "a solve is already in progress for this study",
            ),
            (
                StudyResultStates::UpToDateResultState,
                "the study is up to date",
            ),
            (
                StudyResultStates::FailedResultState,
                "the study was not modified since the failure",
            ),
        ];
        for (state, message) in cases {
            let (mut sims, face) = sim_fixture();
            let pos = sims_with_solvable_study(&mut sims, face);
            sims.study_at_mut(pos).set_result_state(state);
            let error = Studies::model(0).solve(&mut sims, 0).unwrap_err();
            assert_eq!(error.code(), ErrorCode::BadApiCall);
            assert_eq!(error.message(), message, "for {state:?}");
            let last = sims.last_error().get().expect("recorded");
            assert_eq!(last.message(), message);
            assert_eq!(
                sims.study_at(pos).result_state(),
                state,
                "the result state is unchanged"
            );
            assert_eq!(sims.study_at(pos).last_solve_time(), 0, "no run recorded");
        }
    }

    /// A study in OutOfDateResultState passes the §5.2 state gate too: the
    /// pre-check runs and commits, and the step-4 rejection leaves the state
    /// out of date — no run is recorded and no solve details appear.
    #[test]
    fn solve_from_out_of_date_is_rejected_without_solver() {
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.study_at_mut(pos)
            .set_result_state(StudyResultStates::OutOfDateResultState);
        let error = Studies::model(0).solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), NO_SOLVER_MESSAGE);
        let study = sims.study_at(pos);
        assert_eq!(
            study.result_state(),
            StudyResultStates::OutOfDateResultState
        );
        assert_eq!(study.last_solve_time(), 0);
        assert!(study.solve_details().is_none());
        assert_eq!(
            study.precheck_state(),
            PrecheckStates::ReadyToSolvePrecheckState
        );
    }

    /// A not-ready pre-check rejects the solve: code 3, the result state and
    /// last solve time unchanged, and the pre-check state committed as
    /// not-ready with its messages.
    #[test]
    fn solve_rejects_not_ready_precheck() {
        let (mut sims, _face) = sim_fixture();
        // A fresh study with no constraints: the pre-check is not ready.
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        let error = Studies::model(0).solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), "the study is not ready to solve");
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "the study is not ready to solve"
        );
        let study = sims.study_at(0);
        assert_eq!(study.result_state(), StudyResultStates::NoResultState);
        assert_eq!(study.last_solve_time(), 0);
        assert!(study.solve_details().is_none());
        assert_eq!(
            study.precheck_state(),
            PrecheckStates::NotReadyToSolvePrecheckState
        );
        assert_eq!(
            keys(study.precheck_messages()),
            [
                "SimNoStructuralConstraintDefined",
                "SimNoStructuralConstraintInLoadCaseError"
            ]
        );
    }

    /// The §5.2 step-1 type gate: the unknown study type is refused by the
    /// accepted-type helper with code 3 and nothing else runs — the result
    /// state, the last-solve time, the solve details and the pre-check state
    /// all stay as they were. Every other type passes the gate and reaches a
    /// later step (without a configured solver the step-4 submission rejects;
    /// which message that is depends on the pre-check outcome).
    #[test]
    fn solve_type_gate_refuses_only_the_unknown_type() {
        // The unknown type: refused at the gate, nothing changes.
        let mut sims = Simulations::new();
        let study = Study::new(
            1,
            StudyTypes::UnknownStudyType,
            None,
            1,
            owner(),
            0,
            &EntityRegistry::new(),
        )
        .expect("study creation");
        sims.push_study(study);
        let before = sims.study_at(0).precheck_state();
        let error = Studies::document_wide().solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), "this study type cannot be solved");
        let last = sims.last_error().get().expect("recorded");
        assert_eq!(last.message(), "this study type cannot be solved");
        let study = sims.study_at(0);
        assert_eq!(study.result_state(), StudyResultStates::NoResultState);
        assert_eq!(study.last_solve_time(), 0);
        assert!(study.solve_details().is_none());
        assert_eq!(
            study.precheck_state(),
            before,
            "the type gate fires before the pre-check"
        );

        // Every other type passes the gate: the failure (if any) comes from a
        // later step, never from the type gate.
        for study_type in [
            StudyTypes::LinearStaticStressStudyType,
            StudyTypes::ModalFrequenciesStudyType,
            StudyTypes::ThermalStressStudyType,
            StudyTypes::StructuralBucklingStudyType,
            StudyTypes::ThermalStudyType,
            StudyTypes::ElectronicsCoolingStudyType,
            StudyTypes::InjectionMoldingStudyType,
        ] {
            let mut sims = Simulations::new();
            let study = Study::new(1, study_type, None, 1, owner(), 0, &EntityRegistry::new())
                .expect("study creation");
            sims.push_study(study);
            if let Err(error) = Studies::document_wide().solve(&mut sims, 0) {
                assert_eq!(error.code(), ErrorCode::BadApiCall, "for {study_type:?}");
                assert_ne!(
                    error.message(),
                    "this study type cannot be solved",
                    "the type gate passed for {study_type:?}"
                );
            }
        }
    }

    /// A generative study raises on solve and on generateMesh, pointing to
    /// GenerativeStudy.generate(); an unknown study type is refused on solve.
    /// Both reach the generative study through the document-wide view (the
    /// model view excludes generative studies).
    #[test]
    fn solve_and_mesh_raise_for_generative() {
        let mut sims = Simulations::new();
        let generative = Study::new(
            1,
            StudyTypes::GenerativeStudyType,
            None,
            1,
            owner(),
            0,
            &EntityRegistry::new(),
        )
        .expect("generative study");
        sims.push_study(generative);
        let error = Studies::document_wide().solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert!(error.message().contains("GenerativeStudy.generate()"));
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            error.message()
        );
        let error = Studies::document_wide()
            .generate_mesh(&mut sims, 0)
            .unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert!(error.message().contains("GenerativeStudy.generate()"));
        // The model view does not see the generative study: out of range.
        let error = Studies::model(0).solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
    }

    /// An out-of-range index fails with code 3 without recording (§1.2 leaves
    /// the recording to the caller) and without touching anything.
    #[test]
    fn solve_out_of_range() {
        let (mut sims, _face) = sim_fixture();
        let error = Studies::model(0).solve(&mut sims, 7).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert!(sims.last_error().get().is_none());
        let error = Studies::model(0).generate_mesh(&mut sims, 7).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
    }

    // -- generateMesh -------------------------------------------------------------------

    /// A fresh meshing-supporting study with a configured solver meshes
    /// synchronously through the meshing stages: the mesh state ends up to
    /// date, the future is complete and successful, and neither the result
    /// state nor the solve details nor the last solve time change. The mesh
    /// stage flags stop at `/meshes` (ext §6.2 step 5: no `/results`).
    #[test]
    fn generate_mesh_runs_the_meshing_stages() {
        let dir = fresh_solver_dir("mesh");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"{}/argv.txt\"\nexit 0\n",
                dir.display()
            ),
        );
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.set_local_solver(LocalSolver::new(&script));
        let future = Studies::model(0)
            .generate_mesh(&mut sims, 0)
            .expect("meshing supported")
            .expect("not null");
        assert!(future.is_complete());
        assert!(future.is_succeeded());
        assert_eq!(future.progress_percentage(), 100);
        let study = sims.study_at(0);
        assert_eq!(study.mesh_state(), StudyMeshStates::UpToDateMeshState);
        assert_eq!(study.result_state(), StudyResultStates::NoResultState);
        assert_eq!(study.last_solve_time(), 0);
        assert!(study.solve_details().is_none());
        let args = captured_args(&dir);
        assert_eq!(args.len(), 7);
        let flags: Vec<&str> = args[3..].iter().map(String::as_str).collect();
        assert_eq!(flags, ["/breps", "/contacts", "/meshes", "/meshoutput:3"]);
    }

    /// Without a configured solver the mesh request fails with code 3: the
    /// mesh state stays as it was (a fresh solvable study starts at
    /// `NoMeshState`), nothing is recorded beyond the rejection, and the
    /// study keeps its result state, solve details and last-solve time.
    #[test]
    fn generate_mesh_fails_without_a_solver() {
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        assert_eq!(
            sims.study_at(0).mesh_state(),
            StudyMeshStates::NoMeshState,
            "a fresh meshable study starts at NoMeshState"
        );
        let error = Studies::model(0).generate_mesh(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), NO_SOLVER_MESSAGE);
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            NO_SOLVER_MESSAGE
        );
        assert_eq!(sims.study_at(0).mesh_state(), StudyMeshStates::NoMeshState);
        assert_eq!(sims.study_at(0).last_solve_time(), 0);
        assert!(sims.study_at(0).solve_details().is_none());
    }

    /// The §5.2 null conditions, each in its own fixture: meshing not
    /// supported, mesh already up to date, meshing in progress, another job in
    /// progress, results loading — each returns null and records its own
    /// message.
    #[test]
    fn generate_mesh_null_conditions() {
        // (1) The study does not support meshing: electronics cooling.
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::ElectronicsCoolingStudyType, "", &mut sims)
            .expect("add study");
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "the study does not support meshing"
        );
        // (2) The mesh is already up to date.
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.study_at_mut(0)
            .set_mesh_state(StudyMeshStates::UpToDateMeshState);
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "the mesh is already up to date"
        );
        // (3) Meshing is already in progress.
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.study_at_mut(0)
            .set_mesh_state(StudyMeshStates::MeshingMeshState);
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "meshing is already in progress"
        );
        // (4) Any other job in progress: a solve in progress.
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.study_at_mut(0)
            .set_result_state(StudyResultStates::SolvingResultState);
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "another job is in progress for this study"
        );
        // (5) Results are loading.
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.study_at_mut(0)
            .set_result_state(StudyResultStates::LoadingResultState);
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "results are loading for this study"
        );
    }

    /// The null conditions are checked in the §5.2 order: an up-to-date mesh
    /// wins over a solve in progress.
    #[test]
    fn generate_mesh_condition_order() {
        let (mut sims, _face) = sim_fixture();
        Studies::model(0)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .expect("add study");
        sims.study_at_mut(0)
            .set_mesh_state(StudyMeshStates::UpToDateMeshState);
        sims.study_at_mut(0)
            .set_result_state(StudyResultStates::SolvingResultState);
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "the mesh is already up to date"
        );
    }

    // -- the local solve pipeline (§6) ---------------------------------------------------

    /// A fresh directory under the system temp dir for one test: the solver
    /// script, its captured argv and its markers. The name carries the
    /// process id and a per-call sequence, so tests never share one.
    fn fresh_solver_dir(label: &str) -> PathBuf {
        use std::sync::atomic::{AtomicU32, Ordering};
        static SEQ: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "cw-simulation-test-{label}-{}-{}",
            std::process::id(),
            SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).expect("fresh test dir");
        dir
    }

    /// Writes a `#!/bin/sh` solver script with mode 755 into `dir` and
    /// returns its path.
    fn write_solver_script(dir: &Path, name: &str, body: &str) -> PathBuf {
        use std::os::unix::fs::PermissionsExt;
        let path = dir.join(name);
        std::fs::write(&path, body).expect("write solver script");
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o755))
            .expect("solver script mode 755");
        path
    }

    /// The sh loop that picks the solve folder out of the `/folder` argument.
    const FIND_FOLDER: &str = "\
folder=\"\"
prev=\"\"
for a in \"$@\"; do
  if [ \"$prev\" = \"/folder\" ]; then folder=\"$a\"; fi
  prev=\"$a\"
done";

    /// The arguments the solver saw, one per line: the script captured `$@`.
    fn captured_args(dir: &Path) -> Vec<String> {
        std::fs::read_to_string(dir.join("argv.txt"))
            .expect("argv captured")
            .lines()
            .map(str::to_string)
            .collect()
    }

    /// The success run (ext §6.5): the solver writes a wide-string frame and
    /// the result files and exits 0 — the study ends `UpToDateResultState`
    /// with the solver's messages as solve details, the last-solve time is
    /// recorded, the future is complete and successful, the §7.2 result files
    /// are attached to the mesh database, and the mesh state is untouched.
    #[test]
    fn solve_runs_the_solver_to_success() {
        let dir = fresh_solver_dir("success");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\n\
                 printf '%s\\n' \"$@\" > \"{dir}/argv.txt\"\n\
                 {loop}\n\
                 printf '\\016\\000\\000\\000\\014\\000\\000\\000\\002\\000\\000\\000\\110\\000\\151\\000\\000\\000\\000\\000'\n\
                 printf 'mesh-bytes' > \"$folder/0.msh\"\n\
                 printf 'result-bytes' > \"$folder/0.res\"\n\
                 printf '<solver-summary/>' > \"$folder/summary.xml\"\n\
                 printf '<mesh-manifest/>' > \"$folder/meshManifest.xml\"\n\
                 exit 0\n",
                dir = dir.display(),
                loop = FIND_FOLDER
            ),
        );
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        let initial_mesh = sims.study_at(pos).mesh_state();
        sims.set_local_solver(LocalSolver::new(&script));
        let future = Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        assert!(future.is_complete());
        assert!(future.is_succeeded());
        assert_eq!(future.progress_percentage(), 100);
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::UpToDateResultState);
        assert!(study.last_solve_time() > 0);
        assert_eq!(study.mesh_state(), initial_mesh, "solve does not mesh");
        let details = study.solve_details().expect("solve details");
        let texts: Vec<&str> = details.messages().iter().map(|m| m.message()).collect();
        assert_eq!(texts, ["Hi"], "the log frame is the message");
        assert_eq!(
            details.messages()[0].severity(),
            SolveDetailsMessageSeverities::LogSolveDetailsMessageSeverity
        );
        // The §7.2 attachment: 0.msh and 0.res became fragment blobs and
        // the summary and the manifest went to their opaque slots.
        let db = study.mesh_db();
        assert_eq!(db.mesh_fragments().len(), 1);
        assert_eq!(db.values_fragments().len(), 1);
        assert_eq!(db.solver_data_summary(), Some(&b"<solver-summary/>"[..]));
        assert_eq!(
            db.solver_data_mesh_details(),
            Some(&b"<mesh-manifest/>"[..])
        );
        let frag_id = db.mesh_fragments()[0].id;
        let val_id = db.values_fragments()[0].id;
        let db = sims.study_at_mut(pos).mesh_db_mut();
        assert_eq!(db.read_mesh_fragment_blob(frag_id).unwrap(), b"mesh-bytes");
        assert_eq!(
            db.read_values_fragment_blob(val_id).unwrap(),
            b"result-bytes"
        );
    }

    /// The error-file failure (ext §6.4): the solver writes `feacsErrors.xml`
    /// and exits non-zero — the study ends `FailedResultState`, the solve
    /// details carry the error file's descriptions (entities unescaped) at
    /// error severity, the last-solve time is not recorded, the future is
    /// complete and failed, and the run is recorded with code 5.
    #[test]
    fn solve_failure_carries_the_error_file() {
        let dir = fresh_solver_dir("error-file");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\n\
                 printf '%s\\n' \"$@\" > \"{dir}/argv.txt\"\n\
                 {loop}\n\
                 printf '%s\\n' '<?xml version=\"1.0\" encoding=\"UTF-8\"?>' '<Errors>' \
                   '  <error code=\"5015\" description=\"mesh failed &amp; contacts stuck\" warning=\"0\"/>' \
                   '</Errors>' > \"$folder/feacsErrors.xml\"\n\
                 exit 7\n",
                dir = dir.display(),
                loop = FIND_FOLDER
            ),
        );
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.set_local_solver(LocalSolver::new(&script));
        let future = Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        assert!(future.is_complete());
        assert!(!future.is_succeeded());
        assert_eq!(future.errors(), "mesh failed & contacts stuck");
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::FailedResultState);
        assert_eq!(study.last_solve_time(), 0);
        let details = study.solve_details().expect("solve details");
        let texts: Vec<&str> = details.messages().iter().map(|m| m.message()).collect();
        assert_eq!(texts, ["mesh failed & contacts stuck"]);
        assert_eq!(
            details.messages()[0].severity(),
            SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity
        );
        let last = sims.last_error().get().expect("recorded");
        assert_eq!(last.code(), ErrorCode::OperationFailed);
        assert_eq!(last.message(), "mesh failed & contacts stuck");
    }

    /// A non-zero exit without an error file: the solve details and the
    /// failed future carry the exit code, and the study ends
    /// `FailedResultState`.
    #[test]
    fn solve_failure_without_an_error_file() {
        let dir = fresh_solver_dir("exit-code");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"{}/argv.txt\"\nexit 3\n",
                dir.display()
            ),
        );
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.set_local_solver(LocalSolver::new(&script));
        let future = Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        assert!(future.is_complete());
        assert!(!future.is_succeeded());
        assert_eq!(future.errors(), "the solver exited with code 3");
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::FailedResultState);
        assert_eq!(study.last_solve_time(), 0);
        let details = study.solve_details().expect("solve details");
        let texts: Vec<&str> = details.messages().iter().map(|m| m.message()).collect();
        assert_eq!(texts, ["the solver exited with code 3"]);
        let last = sims.last_error().get().expect("recorded");
        assert_eq!(last.code(), ErrorCode::OperationFailed);
        assert_eq!(last.message(), "the solver exited with code 3");
    }

    /// A nonexistent solver path fails the spawn: the study ends
    /// `FailedResultState`, the solve details and the failed future carry the
    /// OS error, and the run is recorded with code 5.
    #[test]
    fn spawn_failure_reports_the_os_error() {
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.set_local_solver(LocalSolver::new("/nonexistent/cw-simulation-solver"));
        let future = Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        assert!(future.is_complete());
        assert!(!future.is_succeeded());
        assert!(future.errors().contains("No such file or directory"));
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::FailedResultState);
        assert_eq!(study.last_solve_time(), 0);
        let details = study.solve_details().expect("solve details");
        let text = details.messages()[0].message();
        assert!(text.contains("the solver could not be started"));
        assert!(text.contains("No such file or directory"));
        let last = sims.last_error().get().expect("recorded");
        assert_eq!(last.code(), ErrorCode::OperationFailed);
        assert_eq!(last.message(), text);
    }

    /// Warning entries do not block a zero exit (ext §6.4): the run succeeds
    /// with the progress messages as solve details, and no last error is
    /// recorded.
    #[test]
    fn warning_entries_do_not_block_success() {
        let dir = fresh_solver_dir("warning");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\n\
                 printf '%s\\n' \"$@\" > \"{dir}/argv.txt\"\n\
                 {loop}\n\
                 printf '%s\\n' '<Errors>' \
                   '  <error code=\"5026\" description=\"a warning only\" warning=\"1\"/>' \
                   '</Errors>' > \"$folder/feacsErrors.xml\"\n\
                 printf '\\016\\000\\000\\000\\014\\000\\000\\000\\002\\000\\000\\000\\110\\000\\151\\000\\000\\000\\000\\000'\n\
                 exit 0\n",
                dir = dir.display(),
                loop = FIND_FOLDER
            ),
        );
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.set_local_solver(LocalSolver::new(&script));
        let future = Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        assert!(
            future.is_succeeded(),
            "{:?}",
            sims.study_at(pos).solve_details()
        );
        let study = sims.study_at(pos);
        assert_eq!(study.result_state(), StudyResultStates::UpToDateResultState);
        assert!(study.last_solve_time() > 0);
        let details = study.solve_details().expect("solve details");
        let texts: Vec<&str> = details.messages().iter().map(|m| m.message()).collect();
        assert_eq!(texts, ["Hi"], "the warning entry is not a message");
        assert!(sims.last_error().get().is_none());
    }

    /// The command line (ext §6.2): `/folder` with the fresh solve folder,
    /// `/ind:` with the pipe's two file descriptors, the solve stage flags
    /// and `/meshoutput:3` — and the six job XML files of §6.1 are in the
    /// solve folder.
    #[test]
    fn solve_passes_the_command_line() {
        let dir = fresh_solver_dir("argv");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"{}/argv.txt\"\nexit 0\n",
                dir.display()
            ),
        );
        let (mut sims, face) = sim_fixture();
        let pos = sims_with_solvable_study(&mut sims, face);
        sims.set_local_solver(LocalSolver::new(&script));
        Studies::model(0)
            .solve(&mut sims, 0)
            .expect("solver configured");
        let args = captured_args(&dir);
        assert_eq!(args.len(), 8);
        assert_eq!(args[0], "/folder");
        let folder = PathBuf::from(&args[1]);
        assert!(folder.starts_with(std::env::temp_dir()));
        assert!(args[2].starts_with("/ind:"));
        let pair = args[2].strip_prefix("/ind:").unwrap();
        let (reader, writer) = pair.split_once(',').unwrap();
        let reader_fd: i32 = reader.parse().unwrap();
        let writer_fd: i32 = writer.parse().unwrap();
        assert!(reader_fd >= 0, "the reader fd is the first number");
        assert!(writer_fd >= 0, "the writer fd is the second number");
        assert_ne!(reader_fd, writer_fd);
        let flags: Vec<&str> = args[3..].iter().map(String::as_str).collect();
        assert_eq!(
            flags,
            [
                "/breps",
                "/contacts",
                "/meshes",
                "/results",
                "/meshoutput:3"
            ]
        );
        // The six job XML files of §6.1 are in the solve folder.
        for name in [
            crate::jobxml::SOLVER_CONTACTS_FILE,
            crate::jobxml::RESULTS_ATTRIBS_FILE,
            crate::jobxml::CONTACTS_OUTPUT_FILE,
            crate::jobxml::CONTACTS_SETTINGS_FILE,
            crate::jobxml::MESH_SETTINGS_FILE,
            crate::jobxml::MODEL_ATTRIBS_FILE,
        ] {
            assert!(folder.join(name).is_file(), "{name} is written");
        }
        std::fs::remove_dir_all(&folder).expect("solve folder removed");
        assert_eq!(
            sims.study_at(pos).result_state(),
            StudyResultStates::UpToDateResultState
        );
    }

    /// With a solver configured, the unknown study type is still refused by
    /// the type gate before the pipeline runs: the solver script never
    /// executes (no marker) and nothing changes. The mesh request is refused
    /// by the §5.2 meshing-support gate the same way.
    #[test]
    fn unknown_study_is_refused_before_the_pipeline() {
        let dir = fresh_solver_dir("non-lss");
        let script = write_solver_script(
            &dir,
            "solver.sh",
            &format!(
                "#!/bin/sh\ntouch \"{}/ran.marker\"\nexit 0\n",
                dir.display()
            ),
        );
        // solve(): the type gate fires first.
        let mut sims = Simulations::new();
        let study = Study::new(
            1,
            StudyTypes::UnknownStudyType,
            None,
            1,
            owner(),
            0,
            &EntityRegistry::new(),
        )
        .expect("study creation");
        sims.push_study(study);
        sims.set_local_solver(LocalSolver::new(&script));
        let error = Studies::document_wide().solve(&mut sims, 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert_eq!(error.message(), "this study type cannot be solved");
        assert!(!dir.join("ran.marker").exists(), "the pipeline never ran");
        assert_eq!(
            sims.study_at(0).result_state(),
            StudyResultStates::NoResultState
        );
        assert_eq!(sims.study_at(0).last_solve_time(), 0);
        // generateMesh(): the meshing-support gate fires first.
        let mut sims = Simulations::new();
        Studies::model(0)
            .add(StudyTypes::ElectronicsCoolingStudyType, "", &mut sims)
            .expect("add study");
        sims.set_local_solver(LocalSolver::new(&script));
        assert!(
            Studies::model(0)
                .generate_mesh(&mut sims, 0)
                .unwrap()
                .is_none()
        );
        assert!(!dir.join("ran.marker").exists(), "the pipeline never ran");
        assert_eq!(
            sims.last_error().get().expect("recorded").message(),
            "the study does not support meshing"
        );
    }

    // -- the futures (§5.4) ----------------------------------------------------------------

    /// The study future's running and terminal states: a running future is
    /// incomplete and unsuccessful with empty texts; success, failure,
    /// warnings and cancellation each end it the §5.4 way.
    #[test]
    fn study_future_states() {
        let mut running = StudyFuture::new();
        assert!(!running.is_complete());
        assert!(!running.is_succeeded());
        assert_eq!(running.progress_percentage(), 0);
        assert_eq!(running.errors(), "");
        assert_eq!(running.warnings(), "");
        assert!(!running.has_errors());
        assert!(!running.has_warnings());
        assert!(running.cancel(), "cancelling a running job takes effect");
        assert!(running.is_complete());
        assert!(!running.is_succeeded());
        assert!(
            !running.cancel(),
            "a completed job cannot be cancelled again"
        );

        let mut succeeded = StudyFuture::new();
        succeeded.finish_success(150);
        assert!(succeeded.is_complete());
        assert!(succeeded.is_succeeded());
        assert_eq!(
            succeeded.progress_percentage(),
            100,
            "progress clamps to 100"
        );

        let mut failed = StudyFuture::new();
        failed.finish_failure("the solve failed");
        assert!(failed.is_complete());
        assert!(!failed.is_succeeded());
        assert_eq!(failed.errors(), "the solve failed");
        assert!(failed.has_errors());
        assert!(!failed.has_warnings());

        let mut warned = StudyFuture::new();
        warned.finish_with_warnings("a warning");
        assert!(warned.is_complete());
        assert!(!warned.is_succeeded());
        assert_eq!(warned.warnings(), "a warning");
        assert!(warned.has_warnings());
        assert!(!warned.has_errors());
    }

    /// The study future derives `core::Future`: polling a running future
    /// registers the waker and reports Pending; finishing the job wakes the
    /// waiter and the next poll is Ready.
    #[test]
    fn study_future_polls() {
        use core::sync::atomic::{AtomicUsize, Ordering};
        use core::task::Context;
        use std::sync::Arc;
        use std::task::Wake;

        struct WakeCounter(AtomicUsize);
        impl Wake for WakeCounter {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }

        let counter = Arc::new(WakeCounter(AtomicUsize::new(0)));
        let waker = Waker::from(counter.clone());
        let mut future = StudyFuture::new();
        let mut context = Context::from_waker(&waker);
        {
            let mut pinned = core::pin::Pin::new(&mut future);
            assert!(
                pinned.as_mut().poll(&mut context).is_pending(),
                "a running job is pending"
            );
        }
        assert_eq!(counter.0.load(Ordering::Relaxed), 0, "not waked yet");
        future.finish_success(100);
        assert_eq!(
            counter.0.load(Ordering::Relaxed),
            1,
            "finishing wakes the waiter"
        );
        let mut pinned = core::pin::Pin::new(&mut future);
        assert!(pinned.as_mut().poll(&mut context).is_ready());
        // A completed future polls Ready without registering a waker.
        let counter2 = Arc::new(WakeCounter(AtomicUsize::new(0)));
        let waker2 = Waker::from(counter2.clone());
        let mut context2 = Context::from_waker(&waker2);
        let mut done = StudyFuture::new();
        done.finish_success(100);
        let mut pinned2 = core::pin::Pin::new(&mut done);
        assert!(pinned2.as_mut().poll(&mut context2).is_ready());
        assert_eq!(counter2.0.load(Ordering::Relaxed), 0);
    }

    /// The cost future: running at −1, cancelling a running lookup succeeds
    /// and completes it unsuccessful at −1, a completed lookup cannot be
    /// cancelled, and a successful lookup reports its cost.
    #[test]
    fn cost_future_states() {
        let mut running = CostFuture::new();
        assert!(!running.is_complete());
        assert!(!running.is_succeeded());
        assert_eq!(running.cost(), -1, "the cost is −1 while running");
        assert!(running.cancel());
        assert!(running.is_complete());
        assert!(!running.is_succeeded());
        assert_eq!(running.cost(), -1);
        assert!(!running.cancel(), "a completed lookup cannot be cancelled");

        let mut succeeded = CostFuture::new();
        succeeded.finish_success(0);
        assert!(succeeded.is_complete());
        assert!(succeeded.is_succeeded());
        assert_eq!(succeeded.cost(), 0, "the local solve costs nothing");
        assert!(!succeeded.cancel());
    }

    /// The cost future derives `core::Future` with the cost as its output:
    /// pending while running, ready with the cost once finished.
    #[test]
    fn cost_future_polls() {
        use core::sync::atomic::{AtomicUsize, Ordering};
        use core::task::{Context, Poll};
        use std::sync::Arc;
        use std::task::Wake;

        struct WakeCounter(AtomicUsize);
        impl Wake for WakeCounter {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }

        let counter = Arc::new(WakeCounter(AtomicUsize::new(0)));
        let waker = Waker::from(counter.clone());
        let mut future = CostFuture::new();
        let mut context = Context::from_waker(&waker);
        {
            let mut pinned = core::pin::Pin::new(&mut future);
            assert!(pinned.as_mut().poll(&mut context).is_pending());
        }
        future.finish_success(7);
        assert_eq!(counter.0.load(Ordering::Relaxed), 1);
        let mut pinned = core::pin::Pin::new(&mut future);
        assert_eq!(pinned.as_mut().poll(&mut context), Poll::Ready(7));
    }

    /// `solveCost` (S-19): null for a generative study, a completed zero-cost
    /// future for every other type, including a deleted study (no deleted
    /// check).
    #[test]
    fn solve_cost_rules() {
        let (r, _face, _cyl, _vertex) = registry_with_face();
        let generative = study_of_type(StudyTypes::GenerativeStudyType, &r);
        assert!(generative.solve_cost().is_none());
        for study_type in [
            StudyTypes::LinearStaticStressStudyType,
            StudyTypes::ModalFrequenciesStudyType,
            StudyTypes::ElectronicsCoolingStudyType,
            StudyTypes::ThermalStudyType,
            StudyTypes::ThermalStressStudyType,
            StudyTypes::StructuralBucklingStudyType,
            StudyTypes::InjectionMoldingStudyType,
            StudyTypes::UnknownStudyType,
        ] {
            let study = study_of_type(study_type, &r);
            let future = study
                .solve_cost()
                .expect("a non-generative study has a cost");
            assert!(future.is_complete());
            assert!(future.is_succeeded());
            assert_eq!(future.cost(), 0);
        }
    }
}
