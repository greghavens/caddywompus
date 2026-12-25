//! The two bridge call shapes over [`ConstraintSystem`](crate::system::ConstraintSystem):
//!
//! - the sketch-side [`SketchSolveBridge`]: the solve protocol with the status triple,
//!   the phase transitions, the constraint-set solve and the error code of a sketch solve;
//! - the assembly-side [`AssemblySolveBridge`]: one system per assembly solve, null-system
//!   guards, the least-motion solve with the assembly defaults (no new constraint, no
//!   excluded bodies, mode 0, redundancy check on, no disturbed-constraint output,
//!   disturbance tolerance 0.0002, restore on) and the assembly solve with relaxation.

use crate::Constraint2D;
use crate::rigid::RigidBody;
use crate::system::{
    AssemblyState, ConstraintHandle, ConstraintStatus, ConstraintSystem, FreedomReport,
    LeastMotionOutcome, SolveReport, SolverError,
};

/// The disturbance tolerance the sketch and assembly wrappers pass to the least-motion
/// solve.
pub const DISTURBANCE_TOLERANCE: f64 = 0.0002;

/// The sketch solve status triple: `(started, entered, offset)`.
///
/// Phase values (one status bit per triple position): `(1,0,0)` solve entry, `(1,1,0)` the
/// constraint-set solve entered, `(1,0,1)` the offset phase, `(0,0,0)` CLEAN — every exit
/// ends at CLEAN, success or failure.
///
/// The recorded traces (what `solve_transitions` records here):
/// - [`SketchSolveBridge::solve`] and [`SketchSolveBridge::solve_subset`]: `(1,0,0)` entry
///   → `(1,1,0)` entered → `(0,0,0)` terminus, success or failure.
///
/// The offset phase belongs to offset curves and their dimensions, which this crate does
/// not model, so no path here produces `(1,0,1)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SolvePhase {
    /// The solve path has started.
    pub started: u8,
    /// The constraint-set solve has been entered.
    pub entered: u8,
    /// The offset phase is active.
    pub offset: u8,
}

impl SolvePhase {
    /// `(1,0,0)`: solve entry.
    pub const ENTRY: Self = Self {
        started: 1,
        entered: 0,
        offset: 0,
    };
    /// `(1,1,0)`: constraint-set solve entered.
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

/// The tolerance a sketch solve runs at, linear and angular alike.
pub const SKETCH_SOLVE_TOLERANCE: f64 = 1e-6;

/// The linear and angular tolerances a sketch solve leaves behind (the defaults).
pub const SKETCH_RESTORED_TOLERANCES: (f64, f64) = (1e-5, 1e-4);

/// The error code reporting an over-constrained (redundant) failure.
pub const OVER_CONSTRAINED: i32 = 14;

/// The two classes a failed sketch solve falls into: over-constrained (error code
/// [`OVER_CONSTRAINED`]) and every other failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FailureClass {
    /// The constraints could not be solved.
    SolvingFailed,
    /// A constraint is implied by (redundant with) the others.
    OverConstrained,
}

impl FailureClass {
    /// The class of an error code.
    #[must_use]
    pub fn of_code(code: i32) -> Self {
        if code == OVER_CONSTRAINED {
            Self::OverConstrained
        } else {
            Self::SolvingFailed
        }
    }

    /// The class key.
    #[must_use]
    pub fn key(self) -> &'static str {
        match self {
            Self::SolvingFailed => "SolvingFailed",
            Self::OverConstrained => "OverConstrained",
        }
    }

    /// A readable message for the class.
    #[must_use]
    pub fn message(self) -> &'static str {
        match self {
            Self::SolvingFailed => "the sketch could not be solved",
            Self::OverConstrained => {
                "the sketch is over-constrained: a constraint repeats what the others already fix"
            }
        }
    }
}

/// The error code a solver error reports through the sketch wrapper: 0 for an invalid
/// handle (a preparation failure), the solver status otherwise.
fn code_of(e: &SolverError) -> i32 {
    match e {
        SolverError::InvalidHandle => 0,
        other => other.status().as_i32(),
    }
}

/// The sketch-side solver wrapper: owns one [`ConstraintSystem`] and drives the solve
/// protocol over it (`solve`, the constraint-set solve, constraint creation, drag,
/// fully-constrained checks, the changed-geometry queries).
#[derive(Clone, Debug)]
pub struct SketchSolveBridge {
    system: ConstraintSystem,
    phase: SolvePhase,
    /// The phase transitions observed during the last solve path, in order (the final
    /// phase is `phase` itself).
    transitions: Vec<SolvePhase>,
    error_code: i32,
    failure: Option<FailureClass>,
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
            error_code: 0,
            failure: None,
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

    /// The error code of the last call: 0 on success and for a preparation failure (an
    /// unknown handle), [`OVER_CONSTRAINED`] for a redundant constraint, otherwise the
    /// solver status of the failure (for example 11 for an inconsistent system).
    #[must_use]
    pub fn error_code(&self) -> i32 {
        self.error_code
    }

    /// The failure class of the last call (`None` after a success).
    #[must_use]
    pub fn error(&self) -> Option<FailureClass> {
        self.failure
    }

    /// The failure class key of the last call (empty after a success).
    #[must_use]
    pub fn error_key(&self) -> &'static str {
        self.failure.map_or("", FailureClass::key)
    }

    /// The failure text: the class message and the detail (empty on success).
    #[must_use]
    pub fn error_message(&self) -> &str {
        &self.error_message
    }

    fn record_success(&mut self) {
        self.error_code = 0;
        self.failure = None;
        self.error_message.clear();
    }

    fn record_failure(&mut self, code: i32, detail: &str) {
        let class = FailureClass::of_code(code);
        self.error_code = code;
        self.failure = Some(class);
        self.error_message = format!("{}: {detail}", class.message());
    }

    /// Runs `f` at the sketch solve tolerance (`1e-6` linear and angular), then sets the
    /// tolerances to the defaults (`1e-5` linear, `1e-4` angular) — whatever they were
    /// before.
    fn at_sketch_tolerance<T>(&mut self, f: impl FnOnce(&mut ConstraintSystem) -> T) -> T {
        self.system
            .set_tolerances(SKETCH_SOLVE_TOLERANCE, SKETCH_SOLVE_TOLERANCE);
        let out = f(&mut self.system);
        let (lin, ang) = SKETCH_RESTORED_TOLERANCES;
        self.system.set_tolerances(lin, ang);
        out
    }

    /// Solves the whole sketch at the sketch solve tolerance: status triple `(1,0,0)` →
    /// `(1,1,0)` → `(0,0,0)`, on success and on failure. A failure leaves the poses as
    /// they were, marks the unmet constraints [`ConstraintStatus::Inconsistent`]
    /// (statuses are never reset) and records the error code and message.
    pub fn solve(&mut self) -> bool {
        self.transitions.clear();
        self.set_phase(SolvePhase::ENTRY);
        self.set_phase(SolvePhase::ENTERED);
        let result = self.at_sketch_tolerance(ConstraintSystem::solve);
        self.set_phase(SolvePhase::CLEAN);
        match result {
            Ok(_) => {
                self.record_success();
                true
            }
            Err(e) => {
                self.record_failure(code_of(&e), &e.to_string());
                false
            }
        }
    }

    /// Solves the parts of the sketch the constraint set touches
    /// ([`ConstraintSystem::solve_constraint_set`]; an empty set is the whole sketch). The
    /// trace is `(1,0,0)` → `(1,1,0)` → `(0,0,0)` whether or not the solve succeeds. An
    /// unknown handle fails the call before the solve with error code 0.
    pub fn solve_subset(&mut self, cons: &[usize]) -> bool {
        self.transitions.clear();
        self.set_phase(SolvePhase::ENTRY);
        self.set_phase(SolvePhase::ENTERED);
        let result = self.at_sketch_tolerance(|s| s.solve_constraint_set(cons));
        self.set_phase(SolvePhase::CLEAN);
        match result {
            Ok(_) => {
                self.record_success();
                true
            }
            Err(e) => {
                self.record_failure(code_of(&e), &e.to_string());
                false
            }
        }
    }

    /// Adds a constraint and moves it in with the least-motion solve (disturbance
    /// tolerance 0.0002, restore on). Returns the handle and whether it was solved. A
    /// redundant constraint — reported redundant by the solve, or an inconsistent one that
    /// the others already imply — records error code [`OVER_CONSTRAINED`]; any other
    /// failure records the solver status.
    pub fn add_constraint(
        &mut self,
        c: Constraint2D,
    ) -> Result<(ConstraintHandle, bool), SolverError> {
        let h = self.system.add_constraint(c)?;
        let status = self
            .at_sketch_tolerance(|s| s.least_motion_solve(Some(h.id), DISTURBANCE_TOLERANCE, true));
        let solved = if status.is_success() {
            self.record_success();
            true
        } else if status == ConstraintStatus::Redundant
            || (status == ConstraintStatus::Inconsistent && self.system.is_implied(h.id)?)
        {
            self.record_failure(OVER_CONSTRAINED, ConstraintStatus::describe(14));
            false
        } else {
            self.record_failure(status.as_i32(), ConstraintStatus::describe(status.as_i32()));
            false
        };
        let h = self.system.handle(h.id).cloned().unwrap_or(h);
        Ok((h, solved))
    }

    fn set_phase(&mut self, p: SolvePhase) {
        self.phase = p;
        self.transitions.push(p);
    }

    /// Drags a body to the target pose while the rest of the system follows.
    /// The code and the message are always updated together.
    pub fn drag(&mut self, body: usize, target: (f64, f64, f64)) -> bool {
        match self.at_sketch_tolerance(|s| s.drag(body, target)) {
            Ok(_) => {
                self.record_success();
                true
            }
            Err(e) => {
                self.record_failure(code_of(&e), &e.to_string());
                false
            }
        }
    }

    /// Whether every body is fully constrained (the full freedom analysis). An analysis
    /// error answers `false`.
    pub fn verify_fully_constrained(&mut self) -> bool {
        self.system.is_fully_constrained().unwrap_or(false)
    }

    /// The light fully-constrained check (freedom bookkeeping without probe solves).
    pub fn verify_fully_constrained_quick(&mut self) -> bool {
        self.system
            .body_freedom_report(true)
            .map(|r| r.bodies.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// The light fully-constrained check with the constraints `excluded` left out (they
    /// are active again afterwards).
    pub fn verify_fully_constrained_quick_excluding(&mut self, excluded: &[usize]) -> bool {
        self.system
            .body_freedom_report_excluding(excluded)
            .map(|r| r.bodies.iter().all(|s| s.constrained))
            .unwrap_or(false)
    }

    /// Whether every active constraint is met.
    #[must_use]
    pub fn all_constraints_met(&self) -> bool {
        self.system.all_constraints_met()
    }

    /// The active constraints that are not met.
    #[must_use]
    pub fn unmet_constraints(&self) -> Vec<ConstraintHandle> {
        self.system.unmet_constraints()
    }

    /// The constraints recorded as failed by the last failed solve.
    #[must_use]
    pub fn rejected_constraints(&self) -> &[usize] {
        self.system.rejected_constraints()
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

    /// Renumbers every body's id to its index.
    pub fn assign_body_ids(&mut self) {
        self.system.assign_body_ids();
    }
}

/// The assembly-side interface wrapper: one [`ConstraintSystem`] per assembly solve,
/// created and released through `new`/`release` (`default` is the null wrapper). Every
/// wrapper call returns the null result when the system is null.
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

    /// Runs a least-motion solve with the assembly defaults: no new constraint, no excluded
    /// bodies, mode 0, redundancy check on, no disturbed-constraint output, disturbance
    /// tolerance 0.0002 and restore on. Returns the solve status, 0 for a null system.
    pub fn least_motion_solve(&mut self) -> i32 {
        self.least_motion_solve_with(None, &[], 0, true, false, DISTURBANCE_TOLERANCE, true)
            .map_or(ConstraintStatus::Null.as_i32(), |o| o.status.as_i32())
    }

    /// Runs a least-motion solve with every input given by the caller. None when the
    /// system is null.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_with(
        &mut self,
        new_con: Option<usize>,
        excluded_bodies: &[usize],
        mode: u32,
        check_redundancy: bool,
        want_disturbed: bool,
        disturbance_tolerance: f64,
        restore: bool,
    ) -> Option<LeastMotionOutcome> {
        self.system.as_mut().map(|s| {
            s.least_motion_solve_with(
                new_con,
                excluded_bodies,
                mode,
                check_redundancy,
                want_disturbed,
                disturbance_tolerance,
                restore,
            )
        })
    }

    /// The two-constraint variant of [`Self::least_motion_solve_with`]. None when the
    /// system is null.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_equal_with(
        &mut self,
        new_cons: [Option<usize>; 2],
        excluded_bodies: &[usize],
        mode: u32,
        check_redundancy: bool,
        want_disturbed: bool,
        disturbance_tolerance: f64,
        restore: bool,
    ) -> Option<LeastMotionOutcome> {
        self.system.as_mut().map(|s| {
            s.least_motion_solve_equal_with(
                new_cons,
                excluded_bodies,
                mode,
                check_redundancy,
                want_disturbed,
                disturbance_tolerance,
                restore,
            )
        })
    }

    /// The assembly solve with relaxation ([`ConstraintSystem::solve_assembly`]): the solve
    /// status and the assembly state. A null system answers status 0 and
    /// [`AssemblyState::Null`].
    pub fn solve_assembly(&mut self, retry: bool, remove: bool) -> (i32, AssemblyState) {
        match self.system.as_mut() {
            None => (ConstraintStatus::Null.as_i32(), AssemblyState::Null),
            Some(s) => {
                let (status, state) = s.solve_assembly(retry, remove);
                (status.as_i32(), state)
            }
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

    /// The per-body freedom analysis. None when the system is null.
    pub fn body_freedom_report(
        &mut self,
        quick: bool,
    ) -> Option<Result<FreedomReport, SolverError>> {
        self.system.as_mut().map(|s| s.body_freedom_report(quick))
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

    fn dist(value: f64) -> Constraint2D {
        Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        }
    }

    fn solver_with_distance(value: f64) -> SketchSolveBridge {
        let mut s = SketchSolveBridge::new();
        {
            let sys = s.system_mut();
            sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
            sys.add_constraint(dist(value)).unwrap();
        }
        s
    }

    /// Two grounded bodies 5 apart held at a distance of 10: no solve can meet it.
    fn unsolvable() -> SketchSolveBridge {
        let mut s = solver_with_distance(10.0);
        s.system_mut().set_grounded(0, true).unwrap();
        s.system_mut().set_grounded(1, true).unwrap();
        s
    }

    #[test]
    fn solve_path_phases() {
        let mut s = solver_with_distance(10.0);
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert!(s.solve());
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert_eq!(s.error_code(), 0);
        assert_eq!(s.error(), None);
        assert_eq!(s.error_key(), "");
    }

    #[test]
    fn failed_solve_ends_at_clean_with_error_recorded() {
        let mut s = unsolvable();
        assert!(!s.solve());
        assert_eq!(s.phase(), SolvePhase::CLEAN);
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(s.error_code(), ConstraintStatus::Inconsistent.as_i32());
        assert_eq!(s.error(), Some(FailureClass::SolvingFailed));
        assert_eq!(s.error_key(), "SolvingFailed");
        assert!(!s.error_message().is_empty());
        assert!(!s.all_constraints_met());
        // The unmet constraint is marked Inconsistent and stays so.
        let h = s.system().handles().next().unwrap().clone();
        assert_eq!(h.status, ConstraintStatus::Inconsistent);
    }

    #[test]
    fn solve_records_the_transition_sequence() {
        let mut s = solver_with_distance(10.0);
        assert!(s.solve());
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
    }

    #[test]
    fn constraint_set_solve_has_its_own_entered_transition() {
        let mut s = solver_with_distance(10.0);
        assert!(s.solve_subset(&[]));
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(s.phase(), SolvePhase::CLEAN);

        let mut bad = unsolvable();
        assert!(!bad.solve_subset(&[]));
        assert_eq!(
            bad.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(bad.error_code(), ConstraintStatus::Inconsistent.as_i32());

        // An unknown handle fails before the solve with error code 0.
        let mut set = solver_with_distance(10.0);
        assert!(!set.solve_subset(&[99]));
        assert_eq!(
            set.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(set.error_code(), 0);
        assert_eq!(set.error(), Some(FailureClass::SolvingFailed));
        assert_eq!(
            (
                set.system().body(1).unwrap().x,
                set.system().body(1).unwrap().y
            ),
            (3.0, 4.0)
        );
    }

    #[test]
    fn failure_classes_follow_the_error_code() {
        assert_eq!(FailureClass::of_code(14), FailureClass::OverConstrained);
        assert_eq!(FailureClass::of_code(11), FailureClass::SolvingFailed);
        assert_eq!(FailureClass::of_code(0), FailureClass::SolvingFailed);
        assert_eq!(FailureClass::OverConstrained.key(), "OverConstrained");
        assert_eq!(FailureClass::SolvingFailed.key(), "SolvingFailed");
    }

    #[test]
    fn adding_a_redundant_constraint_reports_over_constrained() {
        let mut s = SketchSolveBridge::new();
        {
            let sys = s.system_mut();
            let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
            anchored.set_grounded(true);
            sys.add_body(anchored);
            sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        }
        // The same distance of 5 twice: the second is implied.
        let distance = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::dir(1.0, 0.0),
        };
        let (first, solved) = s.add_constraint(distance.clone()).unwrap();
        assert!(solved);
        assert_eq!(s.error_code(), 0);
        assert_eq!(first.status, ConstraintStatus::Solved);
        let (second, solved) = s.add_constraint(distance).unwrap();
        assert!(!solved);
        assert_eq!(s.error_code(), OVER_CONSTRAINED);
        assert_eq!(s.error(), Some(FailureClass::OverConstrained));
        assert_eq!(second.status, ConstraintStatus::Redundant);
        assert_eq!(
            s.system().handle(first.id).unwrap().status,
            ConstraintStatus::Solved
        );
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
            sys.add_constraint(dist(5.0)).unwrap();
        }
        // The distance takes one freedom of the three.
        assert!(!s.verify_fully_constrained());
        assert!(!s.verify_fully_constrained_quick());
        let pin = s
            .system_mut()
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(3.0, 4.0),
            })
            .unwrap();
        s.system_mut()
            .add_constraint(Constraint2D::angle(
                BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                Local::pt(1.0, 0.0),
                Local::pt(1.0, 0.0),
                3,
                0.0,
                0,
            ))
            .unwrap();
        assert!(s.verify_fully_constrained());
        assert!(s.verify_fully_constrained_quick());
        // Leaving the pin out frees the body again.
        assert!(!s.verify_fully_constrained_quick_excluding(&[pin.id]));
        assert!(s.system().handle(pin.id).unwrap().active);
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
        assert_eq!(i.least_motion_solve(), 0);
        assert_eq!(i.solve_assembly(true, false), (0, AssemblyState::Null));
        assert!(i.drag(0, (0.0, 0.0, 0.0)).is_none());
        assert!(i.rigid_clusters().is_none());
        assert!(i.remove_constraint(0).is_none());
        assert!(i.body_freedom_report(true).is_none());
    }

    #[test]
    fn assembly_bridge_least_motion_uses_the_assembly_defaults() {
        let mut i = AssemblySolveBridge::new();
        i.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        i.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        i.system_mut().unwrap().add_constraint(dist(10.0)).unwrap();
        i.system_mut().unwrap().set_journaling(true);
        assert_eq!(i.least_motion_solve(), ConstraintStatus::Solved.as_i32());
        let sys = i.system().unwrap();
        let begin = sys
            .transcript()
            .iter()
            .find(|r| r.call == "least_motion_solve" && r.kind == crate::RecordKind::Begin)
            .unwrap();
        assert_eq!(
            begin.args,
            vec![
                crate::JournalArg::Null,
                crate::JournalArg::Integer(0),
                crate::JournalArg::Flag(true),
                crate::JournalArg::Null,
                crate::JournalArg::Number(DISTURBANCE_TOLERANCE),
                crate::JournalArg::Flag(true),
            ]
        );
        assert_eq!(DISTURBANCE_TOLERANCE, 0.0002);
    }
}
