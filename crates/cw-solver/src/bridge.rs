//! The two bridge call shapes over [`VcssSystem`](crate::system::VcssSystem):
//!
//! - the sketch-side [`SketchConstraintSolver`]: the solve protocol with the status triple,
//!   the phase transitions and the abort behaviour observed in the bridge replay;
//! - the assembly-side [`VCSInterface`]: one system per assembly solve, null-system guards
//!   and the min-movement solve call the crate's wrapper forwards (option 0, redundancy
//!   check on, disturbance tolerance 0.0002, restore on — the crate's wrapper defaults;
//!   native routing: registry §11).
//!
//! Convergence details behind the solve status triple are internal to the solver library;
//! the observable phase transitions and return values are modelled here and the unknowns
//! are registered in `UNCERTAIN.md`.

use crate::rigid::RigidBody;
use crate::system::{BodyStatus, ConHandle, ConStatus, SolveReport, VcssError, VcssSystem};

/// The sketch solve status triple: `(started, entered, offset)`.
///
/// Observable phase values (one status bit per triple position; native
/// bit values: private registry §11): `(1,0,0)` solve entry / abort reset,
/// `(1,1,0)` the entered transition, `(1,0,1)` the observed offset phase, `(0,0,0)` CLEAN —
/// every exit ends at CLEAN, success or failure. The recorded transition
/// orderings per entry, the write timing of the entered transition relative
/// to the native solve, the offset-branch and gate assignments and the
/// abort-site structure: registry §11 (UNCERTAIN U-SOL-1/U-SOL-5 for the
/// rollback and graph effects).
///
/// The crate's modelled traces (what `solve_transitions` records here):
/// - single-constraint `solve`: `(1,0,0)` entry, `(0,0,0)` terminus — no
///   entered step; a failed solve re-sets the status `(1,0,0)` and resets the
///   derived constraint statuses before the terminus.
/// - `solveWithMultiCons`: `(1,0,0)` entry → `(1,1,0)` entered → `(0,0,0)`
///   terminus; failures end at CLEAN with no status re-set.
///
/// This crate has no legacy-offset concept, so `(1,0,1)` is never produced by the modelled
/// paths (UNCERTAIN U-SOL-5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SolvePhase {
    /// The solve path has started.
    pub started: u8,
    /// The Newton solve has been entered.
    pub entered: u8,
    /// The offset phase is active.
    pub offset: u8,
}

impl SolvePhase {
    /// `(1,0,0)`: solve entry / abort reset value.
    pub const ENTRY: Self = Self {
        started: 1,
        entered: 0,
        offset: 0,
    };
    /// `(1,1,0)`: solve proper entered.
    pub const ENTERED: Self = Self {
        started: 1,
        entered: 1,
        offset: 0,
    };
    /// `(1,0,1)`: offset phase (not produced by this crate).
    pub const OFFSET: Self = Self {
        started: 1,
        entered: 0,
        offset: 1,
    };
    /// `(0,0,0)`: normal cleanup.
    pub const CLEAN: Self = Self {
        started: 0,
        entered: 0,
        offset: 0,
    };
}

/// Error codes reported through `errorCode` after a failed solve. UNCERTAIN (U-SOL-3): the
/// native error-code container's location and component: registry §11; its code strings
/// are not verified against the crate's — the observable failure classes are modelled here
/// as crate-assigned codes, native parity unverified.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveErrorCode {
    /// No error.
    Ok,
    /// The solve did not converge.
    NonConvergent,
    /// The constraint Jacobian is singular.
    SingularSystem,
    /// The system handle is null/destroyed.
    NullSystem,
    /// A constraint or body handle does not exist.
    InvalidHandle,
    /// A non-finite value reached the numerical core (N2: kept distinct from
    /// NonConvergent and from a legitimate rank-deficient result).
    Numerical,
}

impl SolveErrorCode {
    /// The numeric code reported by `errorCode`.
    #[must_use]
    pub fn as_i32(self) -> i32 {
        match self {
            Self::Ok => 0,
            Self::NonConvergent => 1,
            Self::SingularSystem => 2,
            Self::NullSystem => 3,
            Self::InvalidHandle => 4,
            Self::Numerical => 5,
        }
    }

    /// String key of the observable failure class (F8: the crate's `error_key` accessor
    /// returns this string, mirroring the native diagnostic accessor's string return —
    /// qualified native spelling: registry §11; the native key strings are unverified —
    /// the native error-code container's location, U-SOL-3: registry §11 — so the keys
    /// are the crate-assigned class names, native parity unverified).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "Ok",
            Self::NonConvergent => "NonConvergent",
            Self::SingularSystem => "SingularSystem",
            Self::NullSystem => "NullSystem",
            Self::InvalidHandle => "InvalidHandle",
            Self::Numerical => "Numerical",
        }
    }

    fn from_error(e: &VcssError) -> Self {
        match e {
            VcssError::NonConvergent { .. } => Self::NonConvergent,
            VcssError::SingularSystem => Self::SingularSystem,
            VcssError::NullSystem => Self::NullSystem,
            VcssError::InvalidHandle => Self::InvalidHandle,
            VcssError::Numerical => Self::Numerical,
        }
    }
}

/// The sketch-side solver wrapper: owns one [`VcssSystem`] and drives the documented solve
/// protocol over it (`solve`, the constraint overload, drag, fully-constrained checks, the
/// changed-geometry queries).
#[derive(Clone, Debug)]
pub struct SketchConstraintSolver {
    system: VcssSystem,
    phase: SolvePhase,
    /// The phase transitions observed during the last solve path, in order (the crate's
    /// recorded local sequence; the final phase is `phase` itself).
    transitions: Vec<SolvePhase>,
    error_code: SolveErrorCode,
    error_message: String,
}

impl Default for SketchConstraintSolver {
    fn default() -> Self {
        Self::new()
    }
}

impl SketchConstraintSolver {
    /// An empty solver over a fresh system.
    #[must_use]
    pub fn new() -> Self {
        Self {
            system: VcssSystem::new(),
            phase: SolvePhase::CLEAN,
            transitions: Vec::new(),
            error_code: SolveErrorCode::Ok,
            error_message: String::new(),
        }
    }

    /// The underlying system.
    #[must_use]
    pub fn system(&self) -> &VcssSystem {
        &self.system
    }

    /// Mutable access to the underlying system (body/constraint creation).
    pub fn system_mut(&mut self) -> &mut VcssSystem {
        &mut self.system
    }

    /// The last solve status triple.
    #[must_use]
    pub fn phase(&self) -> SolvePhase {
        self.phase
    }

    /// The phase transitions observed during the last solve path, in order.
    #[must_use]
    pub fn solve_transitions(&self) -> &[SolvePhase] {
        &self.transitions
    }

    /// `errorCode`: 0 on success, non-zero after a failed solve. The numeric protocol
    /// view; the typed class is [`SketchConstraintSolver::error`].
    #[must_use]
    pub fn error_code(&self) -> i32 {
        self.error_code.as_i32()
    }

    /// The typed failure class of the last recorded error (P-F8: the bridge exposed
    /// only the numeric view; the crate's error classes are observable through this
    /// accessor — the numeric code stays the protocol-facing one).
    #[must_use]
    pub fn error(&self) -> SolveErrorCode {
        self.error_code
    }

    /// `errorMessage`: the failure text (empty on success).
    #[must_use]
    pub fn error_message(&self) -> &str {
        &self.error_message
    }

    /// The single-constraint solve path: status triple `(1,0,0)` on entry, then the solve
    /// (the crate's execution order; native phase ordering: registry §11).
    /// On failure the crate's recorded abort outcome re-sets the status `(1,0,0)` and
    /// resets the derived constraint statuses; every exit ends at `(0,0,0)` and returns
    /// the outcome with the error code and message (the native abort-site structure —
    /// actions and placement: registry §11). The moved poses are not rolled back here —
    /// the bodies stay at the VCS layer (the native rollback placement: registry §11),
    /// and the multi-constraint entry reports failure through its status object (its
    /// abort-site presence: registry §11; UNCERTAIN U-SOL-1).
    pub fn solve(&mut self) -> bool {
        self.transitions.clear();
        self.set_phase(SolvePhase::ENTRY);
        match self.system.solve() {
            Ok(_) => {
                self.set_phase(SolvePhase::CLEAN);
                self.error_code = SolveErrorCode::Ok;
                self.error_message.clear();
                true
            }
            Err(e) => {
                // Crate abort outcome: the recorded phase re-set to (1,0,0) and the
                // derived constraint statuses reset (modelled here; the native
                // abort-site actions, count and placement: registry §11). The crate has
                // no graph; the observable derived state is the constraint status, which
                // is reset here.
                self.set_phase(SolvePhase::ENTRY);
                self.reset_handle_statuses();
                // Crate outcome: every exit of this path ends at (0,0,0).
                self.set_phase(SolvePhase::CLEAN);
                self.error_code = SolveErrorCode::from_error(&e);
                self.error_message = e.to_string();
                false
            }
        }
    }

    /// The constraint overload of the solve path: the crate's recorded trace for
    /// this entry is `(1,0,0)` entry → `(1,1,0)` entered → `(0,0,0)` (the native
    /// write placement of the entered transition relative to the solve: registry §11).
    /// Unlike the single-constraint path there is no abort-boundary re-set on this path
    /// (the reference's abort sites — presence, actions, count and placement: registry §11), and
    /// every exit of this entry — success or failure — ends at the `(0,0,0)` phase with
    /// the outcome returned. The entry takes the constraint set it operates on
    /// (modelled signature: a vector of constraint pointers plus a status object;
    /// the native signature: registry §11);
    /// the crate models the set as handles and fails closed on an unknown id —
    /// the crate's handle-validation convention — before the solve. The VCS-level
    /// effect of a non-empty set on the solved subset is unverified (U-SOL-1):
    /// the modelled solve covers the whole system.
    pub fn solve_with_multi_cons(&mut self, cons: &[usize]) -> bool {
        self.transitions.clear();
        self.set_phase(SolvePhase::ENTRY);
        self.set_phase(SolvePhase::ENTERED);
        // The modelled iteration of the handle slice happens after the entered
        // phase: an unknown handle fails the entry before the solve (the native
        // iteration evidence: registry §11).
        if let Some(missing) = cons.iter().find(|id| self.system.handle(**id).is_none()) {
            self.set_phase(SolvePhase::CLEAN);
            self.error_code = SolveErrorCode::InvalidHandle;
            self.error_message = format!("unknown constraint handle {missing}");
            return false;
        }
        match self.system.solve() {
            Ok(_) => {
                self.set_phase(SolvePhase::CLEAN);
                self.error_code = SolveErrorCode::Ok;
                self.error_message.clear();
                true
            }
            Err(e) => {
                self.set_phase(SolvePhase::CLEAN);
                self.error_code = SolveErrorCode::from_error(&e);
                self.error_message = e.to_string();
                false
            }
        }
    }

    fn set_phase(&mut self, p: SolvePhase) {
        self.phase = p;
        self.transitions.push(p);
    }

    /// Reset every constraint handle status to `Unsolved` (the crate's recorded abort
    /// outcome resets the derived statuses — the abort boundary's placement and
    /// ordering: registry §11).
    fn reset_handle_statuses(&mut self) {
        for h in self.system.constraint_handles_mut() {
            h.status = ConStatus::Unsolved;
        }
    }

    /// `drag`: drags a body to the target pose while the rest of the system follows.
    /// The code and the message are always updated together (F8: the drag path used to
    /// update the code and leave the message stale).
    pub fn drag(&mut self, body: usize, target: (f64, f64, f64)) -> bool {
        match self.system.drag(body, target) {
            Ok(_) => {
                self.error_code = SolveErrorCode::Ok;
                self.error_message.clear();
            }
            Err(e) => {
                self.error_code = SolveErrorCode::from_error(&e);
                self.error_message = e.to_string();
            }
        }
        self.error_code == SolveErrorCode::Ok
    }

    /// String-valued diagnostic: the key of the observable failure class (F8 — the
    /// `errorCode` accessor returns a string; keys are crate-assigned, U-SOL-3).
    #[must_use]
    pub fn error_key(&self) -> &'static str {
        self.error_code.as_str()
    }

    /// `checkFullyConstrained`. A numerical (non-finite) Jacobian cannot certify full
    /// constraint, so the conservative answer is `false`.
    #[must_use]
    pub fn check_fully_constrained(&self) -> bool {
        self.system.is_fully_constrained().unwrap_or(false)
    }

    /// `checkFullyConstrainedLight`: the rank-wise status variant. A numerical
    /// (non-finite) Jacobian cannot certify constraint, so the conservative answer
    /// is `false`.
    #[must_use]
    pub fn check_fully_constrained_light(&self) -> bool {
        self.system
            .body_constrained_status_analysis(true)
            .map(|statuses| statuses.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// `checkFullyConstrainedLight` with an explicit exclusion set of constraint handle
    /// ids — the VCS replay accepts one (F7; the native parameter's spelling:
    /// registry §11). Excluded constraints are dropped BEFORE
    /// the Jacobian is formed, so they contribute no rows.
    #[must_use]
    pub fn check_fully_constrained_light_excluding(&self, excluded: &[usize]) -> bool {
        self.system
            .body_constrained_status_analysis_with_exclusions(excluded)
            .map(|statuses| statuses.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// `isConstraintMet`.
    #[must_use]
    pub fn is_constraint_met(&self) -> bool {
        self.system.is_constraint_met()
    }

    /// `failedConstraints`.
    #[must_use]
    pub fn failed_constraints(&self) -> Vec<ConHandle> {
        self.system.failed_constraints()
    }

    /// `getChangedGeometries`.
    #[must_use]
    pub fn changed_geometries(&self) -> &[usize] {
        self.system.changed_geometries()
    }

    /// `vcsSolveChangedAnyGeometry`.
    #[must_use]
    pub fn solve_changed_any_geometry(&self) -> bool {
        self.system.solve_changed_any_geometry()
    }

    /// `use2DVCS`: this crate models the 2D system only, so always true.
    #[must_use]
    pub fn use_2d_vcs(&self) -> bool {
        true
    }

    /// `isLeafGeometrySet`: true when no constraint touches any body.
    #[must_use]
    pub fn is_leaf_geometry_set(&self) -> bool {
        self.system.leaf_bodies().is_empty()
    }

    /// `autoConstraining`.
    #[must_use]
    pub fn auto_constraining(&self) -> bool {
        self.system.auto_constraining()
    }

    /// `needCheckOverconstraint`.
    #[must_use]
    pub fn need_check_overconstraint(&self) -> bool {
        self.system.need_check_overconstraint()
    }

    /// `setInterruptTestFlag`.
    pub fn set_interrupt_test_flag(&mut self, value: bool) {
        self.system.set_interrupt_tester(value);
    }

    /// `hasInterruptTester`.
    #[must_use]
    pub fn has_interrupt_tester(&self) -> bool {
        self.system.has_interrupt_tester()
    }

    /// `birthday`.
    #[must_use]
    pub fn birthday(&self) -> Option<std::time::SystemTime> {
        self.system.birthday()
    }

    /// `fillupIds`.
    pub fn fillup_ids(&mut self) {
        self.system.fillup_ids();
    }
}

/// The assembly-side interface wrapper: one [`VcssSystem`] per assembly solve, created and
/// destroyed through `make`/`destroy`. Every wrapper call returns the null result when the
/// system is null (the observed wrappers return 0 for a null system).
#[derive(Clone, Debug, Default)]
pub struct VCSInterface {
    system: Option<VcssSystem>,
}

impl VCSInterface {
    /// `make`: a fresh system.
    #[must_use]
    pub fn make() -> Self {
        Self {
            system: Some(VcssSystem::new()),
        }
    }

    /// `destroy`: drops the system; later calls take the null path.
    pub fn destroy(&mut self) {
        self.system = None;
    }

    /// `clear`: empties the system in place (the system handle stays valid).
    pub fn clear(&mut self) {
        if let Some(s) = &mut self.system {
            *s = VcssSystem::new();
        }
    }

    /// `vcsSystem`.
    #[must_use]
    pub fn vcs_system(&self) -> Option<&VcssSystem> {
        self.system.as_ref()
    }

    /// Mutable system access.
    pub fn vcs_system_mut(&mut self) -> Option<&mut VcssSystem> {
        self.system.as_mut()
    }

    /// `createRBody`: None when the system is null.
    pub fn create_rbody(&mut self, body: RigidBody) -> Option<usize> {
        self.system.as_mut().map(|s| s.add_body(body))
    }

    /// The ordinary solve slot. None when the system is null (the wrapper returns 0 for a
    /// null system); otherwise the solve report or the solver error.
    pub fn solve(&mut self) -> Option<Result<SolveReport, VcssError>> {
        self.system.as_mut().map(|s| s.solve())
    }

    /// `solve1Body`. None when the system is null.
    pub fn solve1body(&mut self, body: usize) -> Option<Result<SolveReport, VcssError>> {
        self.system.as_mut().map(|s| s.solve1body(body))
    }

    /// The min-movement solve slot: the crate's wrapper defaults are option 0,
    /// redundancy check on, disturbance tolerance 0.0002 and restore on (the assembly
    /// wrapper's native argument list: registry §11). The slot call's argument shape (registry §11). The
    /// replay returns true unconditionally (status-check mechanics: registry §11); the wrapper
    /// returns false only when the system is null.
    pub fn min_movement_solve(&mut self) -> bool {
        // The crate's assembly-side wrapper defaults (F9; native argument list: registry §11).
        self.min_movement_solve_with(&[], &[], true, &[], 0.0002, true)
    }

    /// Carries the replay inputs through both entries (F9: the bridge used to
    /// hardcode them with no way to carry the replay inputs). The replay returns true
    /// unconditionally (status-check mechanics: registry §11); false only when the system is
    /// null.
    #[allow(clippy::too_many_arguments)]
    pub fn min_movement_solve_with(
        &mut self,
        new_cons: &[usize],
        excluded_bodies: &[usize],
        check_redundancy: bool,
        disturbed_cons: &[usize],
        disturbance_tolerance: f64,
        restore: bool,
    ) -> bool {
        match self.system.as_mut() {
            None => false,
            Some(s) => s.min_movement_solve_with(
                new_cons,
                excluded_bodies,
                check_redundancy,
                disturbed_cons,
                disturbance_tolerance,
                restore,
            ),
        }
    }

    /// `minMovementSolveForEqualCons`: the equal-constraint replay entry, forwarding
    /// the replay inputs (P-F9: the bridge used to forward only the ordinary variant,
    /// so the test claiming both entries exercised one). The replay returns true
    /// unconditionally (status-check mechanics: registry §11); false only when the system is
    /// null.
    #[allow(clippy::too_many_arguments)]
    pub fn min_movement_solve_for_equal_cons_with(
        &mut self,
        new_cons: &[usize],
        excluded_bodies: &[usize],
        check_redundancy: bool,
        disturbed_cons: &[usize],
        disturbance_tolerance: f64,
        restore: bool,
    ) -> bool {
        match self.system.as_mut() {
            None => false,
            Some(s) => s.min_movement_solve_for_equal_cons_with(
                new_cons,
                excluded_bodies,
                check_redundancy,
                disturbed_cons,
                disturbance_tolerance,
                restore,
            ),
        }
    }

    /// `drag`. None when the system is null.
    pub fn drag(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Option<Result<SolveReport, VcssError>> {
        self.system.as_mut().map(|s| s.drag(body, target))
    }

    /// `prioritizedDrag`. None when the system is null.
    pub fn prioritized_drag(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Option<Result<SolveReport, VcssError>> {
        self.system
            .as_mut()
            .map(|s| s.prioritized_drag(body, target))
    }

    /// `formRigidSet`. None when the system is null.
    #[must_use]
    pub fn form_rigid_set(&self) -> Option<Vec<Vec<usize>>> {
        self.system.as_ref().map(|s| s.form_rigid_set())
    }

    /// `bodyConstrainedStatusAnalysis`. None when the system is null; `Err` when the
    /// rank computation hits a non-finite Jacobian (never a silent status).
    #[must_use]
    pub fn body_constrained_status_analysis(
        &self,
        light: bool,
    ) -> Option<Result<Vec<BodyStatus>, VcssError>> {
        self.system
            .as_ref()
            .map(|s| s.body_constrained_status_analysis(light))
    }

    /// `deleteConstraint`. None when the system is null.
    pub fn delete_constraint(&mut self, handle: usize) -> Option<Result<(), VcssError>> {
        self.system.as_mut().map(|s| s.delete_constraint(handle))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::{Constraint2D, GeomPair, Local};
    use crate::rigid::RigidBody;

    fn solver_with_distance(value: f64) -> SketchConstraintSolver {
        let mut s = SketchConstraintSolver::new();
        {
            let sys = s.system_mut();
            sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
            sys.add_constraint(Constraint2D::DistPtPt {
                geom: GeomPair {
                    geom1: Some(0),
                    geom2: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        }
        s
    }

    #[test]
    fn solve_path_phases() {
        let mut s = solver_with_distance(10.0);
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert!(s.solve());
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert_eq!(s.error_code(), 0);
    }

    #[test]
    fn failed_solve_ends_at_clean_with_error_recorded() {
        // A negative distance cannot be met. The crate's recorded failure sequence:
        // the phase re-set (1,0,0) and the derived constraint statuses reset, with
        // the bodies kept in place (native failure-path details are in registry
        // §11); every exit ends at (0,0,0) — the final observable phase is CLEAN
        // after a failed solve too.
        let mut s = solver_with_distance(-5.0);
        assert!(!s.solve());
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTRY, SolvePhase::CLEAN]
        );
        assert_ne!(s.error_code(), 0);
        assert!(!s.error_message().is_empty());
        // The crate's recorded failure path resets the derived constraint
        // statuses.
        assert!(!s.is_constraint_met());
    }

    #[test]
    fn solve_records_the_transition_sequence() {
        let mut s = solver_with_distance(10.0);
        assert!(s.solve());
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::CLEAN]
        );
    }

    #[test]
    fn constraint_overload_has_its_own_entered_transition() {
        // F5: the multi-constraint path has its own recorded phase sequence — entry,
        // entered, then the (0,0,0) terminus — with no abort-boundary re-set
        // (the reference's abort sites — presence, actions, count and placement:
        // registry §11), and every exit of this entry ends at the (0,0,0) phase.
        let mut s = solver_with_distance(10.0);
        assert!(s.solve_with_multi_cons(&[]));
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(s.phase(), SolvePhase::CLEAN);

        let mut bad = solver_with_distance(-5.0);
        assert!(!bad.solve_with_multi_cons(&[]));
        // No abort-boundary re-set on this path (abort-site presence: registry §11):
        // the recorded sequence stays entry → entered → (0,0,0).
        assert_eq!(
            bad.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_ne!(bad.error_code(), 0);

        // The crate's handle-validation convention fails closed on an unknown
        // handle, before the solve, with the recorded error naming it.
        let mut set = solver_with_distance(10.0);
        assert!(!set.solve_with_multi_cons(&[99]));
        assert_eq!(
            set.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(set.error_code(), SolveErrorCode::InvalidHandle.as_i32());
        assert!(set.error_message().contains("99"));
    }

    #[test]
    fn fully_constrained_checks_agree() {
        let mut s = SketchConstraintSolver::new();
        {
            let sys = s.system_mut();
            let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
            anchored.set_grounded(true);
            sys.add_body(anchored);
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
            sys.add_constraint(Constraint2D::DistPtPt {
                geom: GeomPair {
                    geom1: Some(0),
                    geom2: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 5.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        }
        // One free body (3 DOF); the distance removes only one of them.
        assert!(!s.check_fully_constrained());
        // Mate (2 rows) + angle (1 row) remove the remaining DOF.
        s.system_mut()
            .add_constraint(Constraint2D::MatePtPt {
                geom: GeomPair {
                    geom1: Some(0),
                    geom2: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        s.system_mut()
            .add_constraint(Constraint2D::AngleVecVec {
                geom: GeomPair {
                    geom1: Some(0),
                    geom2: Some(1),
                },
                dir1: Local::pt(1.0, 0.0),
                dir2: Local::pt(1.0, 0.0),
                value: 0.0,
            })
            .unwrap();
        assert!(s.check_fully_constrained());
        // The light check agrees on this configuration: since P-F7 both checks are
        // rank-based over the same Jacobian and the same numerical-rank policy
        // ("every body retains no motion" <=> "full column rank"), so they agree by
        // construction.
        assert_eq!(
            s.check_fully_constrained_light(),
            s.check_fully_constrained()
        );
    }

    #[test]
    fn interface_null_system_paths() {
        let mut i = VCSInterface::make();
        assert!(i.vcs_system().is_some());
        assert!(i.solve().is_some());
        i.destroy();
        assert!(i.vcs_system().is_none());
        assert!(i.solve().is_none());
        assert!(i.solve1body(0).is_none());
        assert!(!i.min_movement_solve());
        assert!(i.drag(0, (0.0, 0.0, 0.0)).is_none());
        assert!(i.form_rigid_set().is_none());
        assert!(i.delete_constraint(0).is_none());
    }

    #[test]
    fn interface_min_movement_uses_the_replay_arguments() {
        let mut i = VCSInterface::make();
        i.create_rbody(RigidBody::new(0, 0.0, 0.0, 0.0));
        i.create_rbody(RigidBody::new(1, 3.0, 4.0, 0.0));
        i.vcs_system_mut()
            .unwrap()
            .add_constraint(Constraint2D::DistPtPt {
                geom: GeomPair {
                    geom1: Some(0),
                    geom2: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: -5.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        // Even an unsatisfiable system returns true (status-check mechanics: registry §11).
        assert!(i.min_movement_solve());
    }
}
