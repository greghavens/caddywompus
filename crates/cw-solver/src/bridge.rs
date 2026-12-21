//! The two bridge call shapes over [`VcssSystem`](crate::system::VcssSystem):
//!
//! - the sketch-side [`SketchConstraintSolver`]: the solve protocol with the status triple,
//!   the phase transitions and the abort behaviour observed in the bridge replay;
//! - the assembly-side [`VCSInterface`]: one system per assembly solve, null-system guards
//!   and the min-movement solve call shape (option 0, redundancy check on, reserved
//!   argument 0, disturbance tolerance 0.0002, restore on).
//!
//! Convergence details behind the solve status triple are internal to the solver library;
//! the observable phase transitions and return values are modelled here and the unknowns
//! are registered in `UNCERTAIN.md`.

use crate::rigid::RigidBody;
use crate::system::{BodyStatus, ConHandle, SolveReport, VcssError, VcssSystem};

/// The sketch solve status triple: `(started, entered, offset)`.
///
/// The solve path sets it to `(1,0,0)` on entry, `(1,1,0)` when the solve proper starts,
/// and the offset phase (when legacy offsets are involved) would be `(1,0,1)`; normal
/// cleanup resets it to `(0,0,0)`. An abort resets it to `(1,0,0)` and returns false.
/// This crate has no offset solver, so `(1,0,1)` never occurs here (UNCERTAIN U-SOL-5).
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
/// complete code set is internal to the solver library; the observable failure classes are
/// modelled here.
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
        }
    }

    fn from_error(e: &VcssError) -> Self {
        match e {
            VcssError::NonConvergent { .. } => Self::NonConvergent,
            VcssError::SingularSystem => Self::SingularSystem,
            VcssError::NullSystem => Self::NullSystem,
            VcssError::InvalidHandle => Self::InvalidHandle,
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

    /// `errorCode`: 0 on success, non-zero after a failed solve.
    #[must_use]
    pub fn error_code(&self) -> i32 {
        self.error_code.as_i32()
    }

    /// `errorMessage`: the failure text (empty on success).
    #[must_use]
    pub fn error_message(&self) -> &str {
        &self.error_message
    }

    /// The solve path: status triple `(1,0,0)`, enters `(1,1,0)`, solves, then normal
    /// cleanup resets the triple to `(0,0,0)`. On failure the abort path resets the triple
    /// to `(1,0,0)`, records the error and returns false. The abort also clears the sketch
    /// graph — internal to the solver library, not observable here (UNCERTAIN U-SOL-5).
    pub fn solve(&mut self) -> bool {
        self.phase = SolvePhase::ENTRY;
        self.phase = SolvePhase::ENTERED;
        self.run_solve()
    }

    /// The constraint overload of the solve path: it starts at `(1,0,0)` (the entered
    /// transition belongs to the plain path) and otherwise follows the same protocol.
    pub fn solve_with_multi_cons(&mut self) -> bool {
        self.phase = SolvePhase::ENTRY;
        self.run_solve()
    }

    fn run_solve(&mut self) -> bool {
        match self.system.solve() {
            Ok(_) => {
                self.phase = SolvePhase::CLEAN;
                self.error_code = SolveErrorCode::Ok;
                self.error_message.clear();
                true
            }
            Err(e) => {
                // Abort: reset the phase to (1,0,0) and abort with false.
                self.phase = SolvePhase::ENTRY;
                self.error_code = SolveErrorCode::from_error(&e);
                self.error_message = e.to_string();
                false
            }
        }
    }

    /// `drag`: drags a body to the target pose while the rest of the system follows.
    pub fn drag(&mut self, body: usize, target: (f64, f64, f64)) -> bool {
        self.error_code = match self.system.drag(body, target) {
            Ok(_) => SolveErrorCode::Ok,
            Err(e) => SolveErrorCode::from_error(&e),
        };
        self.error_code == SolveErrorCode::Ok
    }

    /// `checkFullyConstrained`.
    #[must_use]
    pub fn check_fully_constrained(&self) -> bool {
        self.system.is_fully_constrained()
    }

    /// `checkFullyConstrainedLight`: the cheap count-only variant.
    #[must_use]
    pub fn check_fully_constrained_light(&self) -> bool {
        self.system
            .body_constrained_status_analysis(true)
            .iter()
            .all(|s| s.constrained)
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

    /// The min-movement solve slot: option 0, redundancy check on, reserved argument 0,
    /// disturbance tolerance 0.0002 and restore on. The slot's own return is true without
    /// checking solve status; the wrapper returns false only when the system is null.
    pub fn min_movement_solve(&mut self) -> bool {
        match self.system.as_mut() {
            None => false,
            Some(s) => s.min_movement_solve(0.0002, true),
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

    /// `bodyConstrainedStatusAnalysis`. None when the system is null.
    #[must_use]
    pub fn body_constrained_status_analysis(&self, light: bool) -> Option<Vec<BodyStatus>> {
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
            });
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
    fn failed_solve_aborts_to_entry_phase() {
        // A negative distance cannot be met; the solve fails and the abort path resets the
        // phase to (1,0,0) and returns false.
        let mut s = solver_with_distance(-5.0);
        assert!(!s.solve());
        assert_eq!(s.phase(), SolvePhase::ENTRY);
        assert_ne!(s.error_code(), 0);
        assert!(!s.error_message().is_empty());
    }

    #[test]
    fn constraint_overload_starts_at_entry() {
        let mut s = solver_with_distance(10.0);
        assert!(s.solve_with_multi_cons());
        assert_eq!(s.phase(), SolvePhase::CLEAN);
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
            });
        }
        // One free body (3 DOF); the distance removes only one of them.
        assert!(!s.check_fully_constrained());
        // Mate (2 rows) + angle (1 row) remove the remaining DOF.
        s.system_mut().add_constraint(Constraint2D::MatePtPt {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        });
        s.system_mut().add_constraint(Constraint2D::AngleVecVec {
            geom: GeomPair {
                geom1: Some(0),
                geom2: Some(1),
            },
            dir1: Local::pt(1.0, 0.0),
            dir2: Local::pt(1.0, 0.0),
            value: 0.0,
        });
        assert!(s.check_fully_constrained());
        // The light (count-only) check agrees on this configuration; it is a proxy and
        // can diverge from the rank-based check on redundant systems (U-SOL-2).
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
            });
        // Even an unsatisfiable system returns true: the slot does not check status.
        assert!(i.min_movement_solve());
    }
}
