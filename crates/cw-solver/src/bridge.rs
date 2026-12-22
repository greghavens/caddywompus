//! The two bridge call shapes over [`ConstraintSystem`](crate::system::ConstraintSystem):
//!
//! - the sketch-side [`SketchSolveBridge`]: the solve protocol with the status triple,
//!   the phase transitions and the abort behaviour observed in the bridge replay;
//! - the assembly-side [`AssemblySolveBridge`]: one system per assembly solve, null-system guards
//!   and the least-motion solve call the crate's wrapper forwards (option 0, redundancy
//!   check on, disturbance tolerance 0.0002, restore on — the crate's wrapper defaults).
//!
//! Convergence details behind the solve status triple are internal to the solver library;
//! the observable phase transitions and return values are modelled here and the unknowns
//! are registered in `UNCERTAIN.md`.

use crate::rigid::RigidBody;
use crate::system::{
    BodyStatus, ConstraintHandle, ConstraintStatus, ConstraintSystem, SolveReport, SolverError,
};

/// The sketch solve status triple: `(started, entered, offset)`.
///
/// Observable phase values (one status bit per triple position): `(1,0,0)` solve entry /
/// abort reset, `(1,1,0)` the entered transition, `(1,0,1)` the observed offset phase,
/// `(0,0,0)` CLEAN — every exit ends at CLEAN, success or failure (UNCERTAIN
/// U-SOL-1/U-SOL-5 for the rollback and graph effects).
///
/// The crate's modelled traces (what `solve_transitions` records here):
/// - single-constraint `solve`: `(1,0,0)` entry, `(0,0,0)` terminus — no
///   entered step; a failed solve re-sets the status `(1,0,0)` and resets the
///   derived constraint statuses before the terminus.
/// - [`SketchSolveBridge::solve_subset`]: `(1,0,0)` entry → `(1,1,0)` entered → `(0,0,0)`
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

/// Error codes reported through [`SketchSolveBridge::error_code`] after a failed solve.
/// UNCERTAIN (U-SOL-3): the observable failure classes are modelled here as crate-assigned
/// codes; parity with the reference codes is unverified.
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
    /// The numeric code reported by [`SketchSolveBridge::error_code`].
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
    /// returns this string; the keys are the crate-assigned class names, and parity with
    /// the reference keys is unverified, U-SOL-3).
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

    fn from_error(e: &SolverError) -> Self {
        match e {
            SolverError::NonConvergent { .. } => Self::NonConvergent,
            SolverError::SingularSystem => Self::SingularSystem,
            SolverError::NullSystem => Self::NullSystem,
            SolverError::InvalidHandle => Self::InvalidHandle,
            SolverError::Numerical => Self::Numerical,
        }
    }
}

/// The sketch-side solver wrapper: owns one [`ConstraintSystem`] and drives the documented solve
/// protocol over it (`solve`, the constraint overload, drag, fully-constrained checks, the
/// changed-geometry queries).
#[derive(Clone, Debug)]
pub struct SketchSolveBridge {
    system: ConstraintSystem,
    phase: SolvePhase,
    /// The phase transitions observed during the last solve path, in order (the crate's
    /// recorded local sequence; the final phase is `phase` itself).
    transitions: Vec<SolvePhase>,
    error_code: SolveErrorCode,
    error_message: String,
}

impl Default for SketchSolveBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl SketchSolveBridge {
    /// An empty solver over a fresh system.
    #[must_use]
    pub fn new() -> Self {
        Self {
            system: ConstraintSystem::new(),
            phase: SolvePhase::CLEAN,
            transitions: Vec::new(),
            error_code: SolveErrorCode::Ok,
            error_message: String::new(),
        }
    }

    /// The underlying system.
    #[must_use]
    pub fn system(&self) -> &ConstraintSystem {
        &self.system
    }

    /// Mutable access to the underlying system (body/constraint creation).
    pub fn system_mut(&mut self) -> &mut ConstraintSystem {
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

    /// The error code: 0 on success, non-zero after a failed solve. The numeric protocol
    /// view; the typed class is [`SketchSolveBridge::error`].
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

    /// The failure text (empty on success).
    #[must_use]
    pub fn error_message(&self) -> &str {
        &self.error_message
    }

    /// The single-constraint solve path: status triple `(1,0,0)` on entry, then the solve
    /// (the crate's execution order).
    /// On failure the crate's recorded abort outcome re-sets the status `(1,0,0)` and
    /// resets the derived constraint statuses; every exit ends at `(0,0,0)` and returns
    /// the outcome with the error code and message. The moved poses are not rolled back
    /// here — the bodies stay at the system layer, and the subset entry reports
    /// failure by returning `false` and exposing the recorded error code and message
    /// through its accessors (UNCERTAIN U-SOL-1).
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
                // derived constraint statuses reset (modelled here). The crate has no
                // graph; the observable derived
                // state is the constraint status, which is reset here.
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
    /// this entry is `(1,0,0)` entry → `(1,1,0)` entered → `(0,0,0)`.
    /// Unlike the single-constraint path there is no abort-boundary re-set on this path,
    /// and every exit of this entry — success or failure — ends at the `(0,0,0)` phase
    /// with the outcome returned. The entry takes the constraint set it operates on
    /// (the crate models the set as the handle slice `cons: &[usize]`) and fails closed on
    /// an unknown id — the crate's handle-validation convention — before the solve. The
    /// system-level
    /// effect of a non-empty set on the solved subset is unverified (U-SOL-1):
    /// the modelled solve covers the whole system.
    pub fn solve_subset(&mut self, cons: &[usize]) -> bool {
        self.transitions.clear();
        self.set_phase(SolvePhase::ENTRY);
        self.set_phase(SolvePhase::ENTERED);
        // The modelled iteration of the handle slice happens after the entered
        // phase: an unknown handle fails the entry before the solve.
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
    /// outcome resets the derived statuses at the abort boundary).
    fn reset_handle_statuses(&mut self) {
        for h in self.system.constraint_handles_mut() {
            h.status = ConstraintStatus::Unsolved;
        }
    }

    /// Drags a body to the target pose while the rest of the system follows.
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

    /// String-valued diagnostic: the key of the observable failure class (F8 — a
    /// string-returning error accessor; keys are crate-assigned, U-SOL-3).
    #[must_use]
    pub fn error_key(&self) -> &'static str {
        self.error_code.as_str()
    }

    /// Whether the whole system is fully constrained. A numerical (non-finite) Jacobian
    /// cannot certify full
    /// constraint, so the conservative answer is `false`.
    #[must_use]
    pub fn verify_fully_constrained(&self) -> bool {
        self.system.is_fully_constrained().unwrap_or(false)
    }

    /// The quick fully-constrained check: the rank-wise status variant. A numerical
    /// (non-finite) Jacobian cannot certify constraint, so the conservative answer
    /// is `false`.
    #[must_use]
    pub fn verify_fully_constrained_quick(&self) -> bool {
        self.system
            .body_freedom_report(true)
            .map(|statuses| statuses.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// The quick fully-constrained check with an explicit exclusion set of constraint
    /// handle ids (F7). Excluded constraints are
    /// dropped BEFORE
    /// the Jacobian is formed, so they contribute no rows.
    #[must_use]
    pub fn verify_fully_constrained_quick_excluding(&self, excluded: &[usize]) -> bool {
        self.system
            .body_freedom_report_excluding(excluded)
            .map(|statuses| statuses.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// Whether every active constraint is met.
    #[must_use]
    pub fn all_constraints_met(&self) -> bool {
        self.system.all_constraints_met()
    }

    /// The constraints that failed the last solve.
    #[must_use]
    pub fn unmet_constraints(&self) -> Vec<ConstraintHandle> {
        self.system.unmet_constraints()
    }

    /// The bodies the last solve moved.
    #[must_use]
    pub fn moved_bodies(&self) -> &[usize] {
        self.system.moved_bodies()
    }

    /// Whether the last solve moved any body.
    #[must_use]
    pub fn solve_moved_anything(&self) -> bool {
        self.system.solve_moved_anything()
    }

    /// Whether the 2D system is in use: this crate models the 2D system only, so always
    /// true.
    #[must_use]
    pub fn is_planar(&self) -> bool {
        true
    }

    /// True when no constraint touches any body.
    #[must_use]
    pub fn leaf_bodies_empty(&self) -> bool {
        self.system.leaf_bodies().is_empty()
    }

    /// The system's auto-constraining flag.
    #[must_use]
    pub fn infers_constraints(&self) -> bool {
        self.system.infers_constraints()
    }

    /// The system's over-constraint check flag.
    #[must_use]
    pub fn overconstraint_check(&self) -> bool {
        self.system.overconstraint_check()
    }

    /// Sets the system's interrupt-test flag.
    pub fn set_interrupt_requested(&mut self, value: bool) {
        self.system.set_interruptible(value);
    }

    /// Whether the system is interruptible.
    #[must_use]
    pub fn is_interruptible(&self) -> bool {
        self.system.is_interruptible()
    }

    /// The system's creation instant.
    #[must_use]
    pub fn created_at(&self) -> Option<std::time::SystemTime> {
        self.system.created_at()
    }

    /// Assigns ids to bodies that lack one.
    pub fn assign_body_ids(&mut self) {
        self.system.assign_body_ids();
    }
}

/// The assembly-side interface wrapper: one [`ConstraintSystem`] per assembly solve, created and
/// released through `new`/`release` (`default` is the null wrapper). Every wrapper call
/// returns the null result when the system is null (the observed wrappers return 0 for a
/// null system).
#[derive(Clone, Debug, Default)]
pub struct AssemblySolveBridge {
    system: Option<ConstraintSystem>,
}

impl AssemblySolveBridge {
    /// A wrapper over a fresh system (unlike `default`, which holds none).
    #[must_use]
    pub fn new() -> Self {
        Self {
            system: Some(ConstraintSystem::new()),
        }
    }

    /// Drops the system; later calls take the null path.
    pub fn release(&mut self) {
        self.system = None;
    }

    /// Empties the system in place (the system handle stays valid).
    pub fn clear(&mut self) {
        if let Some(s) = &mut self.system {
            *s = ConstraintSystem::new();
        }
    }

    /// The system, or None when it is null.
    #[must_use]
    pub fn system(&self) -> Option<&ConstraintSystem> {
        self.system.as_ref()
    }

    /// Mutable system access.
    pub fn system_mut(&mut self) -> Option<&mut ConstraintSystem> {
        self.system.as_mut()
    }

    /// Adds a rigid body. None when the system is null.
    pub fn add_body(&mut self, body: RigidBody) -> Option<usize> {
        self.system.as_mut().map(|s| s.add_body(body))
    }

    /// Solves the system. None when the system is null; otherwise the solve report or the
    /// solver error.
    pub fn solve(&mut self) -> Option<Result<SolveReport, SolverError>> {
        self.system.as_mut().map(|s| s.solve())
    }

    /// Solves for one body. None when the system is null.
    pub fn solve_body(&mut self, body: usize) -> Option<Result<SolveReport, SolverError>> {
        self.system.as_mut().map(|s| s.solve_body(body))
    }

    /// Runs a least-motion solve with the crate's defaults: option 0, redundancy check
    /// on, disturbance tolerance 0.0002 and restore on. The replay returns true
    /// unconditionally; this method returns false only when the system is null.
    pub fn least_motion_solve(&mut self) -> bool {
        // The crate's assembly-side wrapper defaults (F9).
        self.least_motion_solve_with(&[], &[], true, &[], 0.0002, true)
    }

    /// Carries the six Rust inputs through both entries (F9: the bridge used to
    /// hardcode them with no way to carry the inputs). The replay returns true
    /// unconditionally; false only when the system is null.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_with(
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
            Some(s) => s.least_motion_solve_with(
                new_cons,
                excluded_bodies,
                check_redundancy,
                disturbed_cons,
                disturbance_tolerance,
                restore,
            ),
        }
    }

    /// The equal-constraint replay entry, forwarding the six Rust inputs (P-F9: the
    /// bridge used to forward only the ordinary variant, so the test claiming both
    /// entries exercised one). The replay returns true unconditionally; false only when
    /// the system is null.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_equal_with(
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
            Some(s) => s.least_motion_solve_equal_with(
                new_cons,
                excluded_bodies,
                check_redundancy,
                disturbed_cons,
                disturbance_tolerance,
                restore,
            ),
        }
    }

    /// Drags a body. None when the system is null.
    pub fn drag(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Option<Result<SolveReport, SolverError>> {
        self.system.as_mut().map(|s| s.drag(body, target))
    }

    /// Prioritized drag of a body. None when the system is null.
    pub fn drag_with_priorities(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Option<Result<SolveReport, SolverError>> {
        self.system
            .as_mut()
            .map(|s| s.drag_with_priorities(body, target))
    }

    /// The rigid clusters of the system. None when the system is null.
    #[must_use]
    pub fn rigid_clusters(&self) -> Option<Vec<Vec<usize>>> {
        self.system.as_ref().map(|s| s.rigid_clusters())
    }

    /// Per-body freedom report. None when the system is null; `Err` when the
    /// rank computation hits a non-finite Jacobian (never a silent status).
    #[must_use]
    pub fn body_freedom_report(&self, quick: bool) -> Option<Result<Vec<BodyStatus>, SolverError>> {
        self.system.as_ref().map(|s| s.body_freedom_report(quick))
    }

    /// Deletes a constraint. None when the system is null.
    pub fn remove_constraint(&mut self, handle: usize) -> Option<Result<(), SolverError>> {
        self.system.as_mut().map(|s| s.remove_constraint(handle))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::{BodyPair, Constraint2D, Local};
    use crate::rigid::RigidBody;

    fn solver_with_distance(value: f64) -> SketchSolveBridge {
        let mut s = SketchSolveBridge::new();
        {
            let sys = s.system_mut();
            sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
            sys.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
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
        // the bodies kept in place; every exit ends at (0,0,0) — the final observable
        // phase is CLEAN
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
        assert!(!s.all_constraints_met());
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
        // F5: the subset path has its own recorded phase sequence — entry,
        // entered, then the (0,0,0) terminus — with no abort-boundary re-set, and
        // every exit of this entry ends at the (0,0,0) phase.
        let mut s = solver_with_distance(10.0);
        assert!(s.solve_subset(&[]));
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(s.phase(), SolvePhase::CLEAN);

        let mut bad = solver_with_distance(-5.0);
        assert!(!bad.solve_subset(&[]));
        // No abort-boundary re-set on this path: the recorded sequence stays
        // entry → entered → (0,0,0).
        assert_eq!(
            bad.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_ne!(bad.error_code(), 0);

        // The crate's handle-validation convention fails closed on an unknown
        // handle, before the solve, with the recorded error naming it.
        let mut set = solver_with_distance(10.0);
        assert!(!set.solve_subset(&[99]));
        assert_eq!(
            set.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(set.error_code(), SolveErrorCode::InvalidHandle.as_i32());
        assert!(set.error_message().contains("99"));
    }

    #[test]
    fn fully_constrained_checks_agree() {
        let mut s = SketchSolveBridge::new();
        {
            let sys = s.system_mut();
            let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
            anchored.set_grounded(true);
            sys.add_body(anchored);
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
            sys.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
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
        assert!(!s.verify_fully_constrained());
        // Mate (2 rows) + angle (1 row) remove the remaining DOF.
        s.system_mut()
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        s.system_mut()
            .add_constraint(Constraint2D::DirectionAngle {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                dir1: Local::pt(1.0, 0.0),
                dir2: Local::pt(1.0, 0.0),
                value: 0.0,
            })
            .unwrap();
        assert!(s.verify_fully_constrained());
        // The quick check agrees on this configuration: since P-F7 both checks are
        // rank-based over the same Jacobian and the same numerical-rank policy
        // ("every body retains no motion" <=> "full column rank"), so they agree by
        // construction.
        assert_eq!(
            s.verify_fully_constrained_quick(),
            s.verify_fully_constrained()
        );
    }

    #[test]
    fn assembly_bridge_null_system_paths() {
        let mut i = AssemblySolveBridge::new();
        assert!(i.system().is_some());
        assert!(i.solve().is_some());
        i.release();
        assert!(i.system().is_none());
        assert!(i.solve().is_none());
        assert!(i.solve_body(0).is_none());
        assert!(!i.least_motion_solve());
        assert!(i.drag(0, (0.0, 0.0, 0.0)).is_none());
        assert!(i.rigid_clusters().is_none());
        assert!(i.remove_constraint(0).is_none());
    }

    #[test]
    fn assembly_bridge_least_motion_uses_the_replay_arguments() {
        let mut i = AssemblySolveBridge::new();
        i.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        i.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        i.system_mut()
            .unwrap()
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: -5.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        // Even an unsatisfiable system returns true.
        assert!(i.least_motion_solve());
    }
}
