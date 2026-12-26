//! The stages of the whole-system solve, in the order the solve runs them: the pre-solve
//! check, then the quick solve, and when it gives no verdict the closed-form placement of
//! points and the numeric solve.
//!
//! The pre-solve check runs after the preparation pass (groups built, constraints
//! prepared): an active constraint whose bodies are all fixed and that is not met makes
//! the solve fail at once with the inconsistent status, before any body moves. Under the
//! [`solve_mode::SKIP_FIXED_CHECK`] bit a constraint between two grounded bodies is left
//! to the solve instead.
//!
//! Only bodies with no pose variables and no variable radius are fixed here.
//! A body constrained by other equations can still move to satisfy them.
//!
//! [`solve_mode::SKIP_FIXED_CHECK`]: super::solve_mode::SKIP_FIXED_CHECK

use super::{ConstraintStatus, ConstraintSystem, SolveReport, SolverError};
use crate::constraints::Constraint2D;

impl ConstraintSystem {
    /// The whole-system solve over `list`, moving only `movable` (all when `None`): the
    /// quick solve first (see `body1`); when it gives no verdict, the closed-form
    /// placement of points (see `reduction`), then the numeric solve.
    pub(super) fn do_solve(
        &mut self,
        list: &[(u64, Constraint2D)],
        movable: Option<&[usize]>,
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        self.validate_poses(None)?;
        if self.quick_solve_two(movable) == ConstraintStatus::Solved {
            return Ok(SolveReport {
                iterations: 0,
                converged: true,
                final_residual: 0.0,
                attempts: 0,
                status: self.success_status(),
            });
        }
        self.analytic_placement(movable);
        self.newton_solve_with(list, movable, priority)
    }

    /// Whether a body counts as fixed for the pre-solve check.
    fn fixed_for_solve(&self, b: usize) -> bool {
        self.bodies.get(b).is_some_and(|body| {
            let state = body.state();
            state.translation_dof == 0 && state.rotation_dof == 0 && !self.is_radius_variable(b)
        })
    }

    /// The pre-solve check: [`SolverError::Inconsistent`] (no iterations) when an active
    /// constraint touching only fixed bodies is not met.
    pub(super) fn pre_solve_check(&self) -> Result<(), SolverError> {
        let skip_grounded = self.solve_mode & super::solve_mode::SKIP_FIXED_CHECK != 0;
        for (h, c) in &self.constraints {
            if !h.active {
                continue;
            }
            let bodies = c.bodies();
            if bodies.is_empty() || !bodies.iter().all(|&b| self.fixed_for_solve(b)) {
                continue;
            }
            if self.handle_met(h.id, c) {
                continue;
            }
            let pair_grounded = [h.body_a, h.body_b]
                .iter()
                .all(|b| b.is_some_and(|b| self.bodies.get(b).is_some_and(|x| x.grounded)));
            if skip_grounded && pair_grounded {
                continue;
            }
            return Err(SolverError::Inconsistent { iterations: 0 });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use crate::constraints::{BodyPair, Constraint2D, Local};
    use crate::rigid::RigidBody;
    use crate::system::{ConstraintSystem, SolverError, solve_mode};

    fn grounded(id: usize, x: f64) -> RigidBody {
        let mut b = RigidBody::new(id, x, 0.0, 0.0);
        b.set_grounded(true);
        b
    }

    /// Two grounded bodies 1 apart, a free one, and an unmet coincidence between the
    /// grounded two.
    fn stuck() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0));
        s.add_body(grounded(1, 1.0));
        s.add_body(RigidBody::new(2, 5.0, 5.0, 0.0));
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(2),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s
    }

    #[test]
    fn an_unmet_constraint_between_fixed_bodies_fails_before_anything_moves() {
        let mut s = stuck();
        assert_eq!(
            s.solve().unwrap_err(),
            SolverError::Inconsistent { iterations: 0 }
        );
        let b = s.body(2).unwrap();
        assert_eq!((b.x, b.y), (5.0, 5.0));
    }

    #[test]
    fn driven_pose_is_fixed_but_the_grounded_pair_exception_does_not_apply() {
        let mut s = stuck();
        let body = s.body_mut(1).unwrap();
        body.set_grounded(false);
        body.externally_driven = true;
        s.set_solve_mode(solve_mode::SKIP_FIXED_CHECK);
        assert_eq!(
            s.solve().unwrap_err(),
            SolverError::Inconsistent { iterations: 0 }
        );
        assert_eq!(s.body(2).unwrap().x, 5.);
        s.set_radius_variable(1, true).unwrap();
        assert!(!s.fixed_for_solve(1));
        s.set_radius_variable(1, false).unwrap();
        let body = s.body_mut(1).unwrap();
        body.externally_driven = false;
        body.rotation_locked = true;
        assert!(!s.fixed_for_solve(1));
        assert!(s.solve().is_ok());
    }

    #[test]
    fn the_skip_bit_leaves_two_grounded_bodies_to_the_solve() {
        let mut s = stuck();
        s.set_solve_mode(solve_mode::SKIP_FIXED_CHECK);
        s.prepare();
        assert!(s.pre_solve_check().is_ok());
    }
}
