//! The sketch's geometric interface to the solver: the calls the sketch makes to put its
//! geometry and its constraints into a [`ConstraintSystem`], each given in sketch
//! coordinates and turned into the body-local form the constraints carry.
//!
//! Every sketch entity the solver moves is one rigid body (a point, a line, a circle with
//! a variable radius); fixed directions such as the sketch axes are grounded bodies. A
//! constraint is created against the bodies' current poses: the points, lines and
//! directions it names are converted into each body's own frame at creation, so the
//! constraint follows the bodies from then on.
//!
//! Creation only adds a constraint. [`SketchSolverInterface::solve_new`] then moves it in
//! with the least-motion solve at the sketch tolerance and reports the outcome:
//! solved, over-constrained (the constraint is implied by the others), or failed.

use crate::bridge::{DISTURBANCE_TOLERANCE, SKETCH_RESTORED_TOLERANCES, SKETCH_SOLVE_TOLERANCE};
use crate::constraints::{BodyPair, Constraint2D, DistanceMode, Local};
use crate::rigid::RigidBody;
use crate::system::{ConstraintStatus, ConstraintSystem, SolverError};

/// A point or direction in sketch coordinates.
pub type Xy = (f64, f64);

/// The outcome of moving a new or changed constraint in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveOutcome {
    /// Every active constraint is met.
    Solved,
    /// The constraint is implied by the others.
    OverConstrained,
    /// The constraints cannot all be met.
    Failed(ConstraintStatus),
}

/// The sketch's solver interface over one system.
#[derive(Clone, Debug, Default)]
pub struct SketchSolverInterface {
    system: ConstraintSystem,
}

impl SketchSolverInterface {
    /// An interface over an empty system.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The underlying system.
    #[must_use]
    pub fn system(&self) -> &ConstraintSystem {
        &self.system
    }

    /// Mutable access to the underlying system.
    pub fn system_mut(&mut self) -> &mut ConstraintSystem {
        &mut self.system
    }

    /// A rigid body with its frame at `origin`, turned by `angle`. Returns the body index.
    pub fn create_rbody(&mut self, origin: Xy, angle: f64) -> usize {
        let id = self.system.body_count();
        self.system
            .add_body(RigidBody::new(id, origin.0, origin.1, angle))
    }

    /// Grounds `body`: the solver never moves it.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn ground(&mut self, body: usize) -> Result<(), SolverError> {
        self.system.set_grounded(body, true)
    }

    /// Gives every body its geometry kind from the constraints on it (see
    /// [`ConstraintSystem::initialize`]); call it once the system is built, before
    /// solving.
    pub fn initialize(&mut self) {
        self.system.initialize();
    }

    /// Removes `body`'s rotation freedom: it only translates in every solve.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn remove_rotation_freedom(&mut self, body: usize) -> Result<(), SolverError> {
        self.system.lock_rotation(body, None)
    }

    /// A circle body centred at `center` with a variable radius starting at `radius`.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] when the body cannot be set up.
    pub fn variable_circle(&mut self, center: Xy, radius: f64) -> Result<usize, SolverError> {
        let body = self.create_rbody(center, 0.0);
        self.system.set_radius(body, radius)?;
        self.system.set_radius_variable(body, true)?;
        Ok(body)
    }

    /// Makes a circle's radius fixed (`true`) or variable again (`false`).
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn set_invariable(&mut self, circle: usize, invariable: bool) -> Result<(), SolverError> {
        self.system.set_radius_variable(circle, !invariable)
    }

    fn pose(&self, body: usize) -> Result<(f64, f64, f64), SolverError> {
        let b = self.system.body(body).ok_or(SolverError::InvalidHandle)?;
        Ok((b.x, b.y, b.angle))
    }

    /// `p` (sketch coordinates) in the frame of `body`.
    fn local_point(&self, body: usize, p: Xy) -> Result<Local, SolverError> {
        let (x, y, a) = self.pose(body)?;
        let (dx, dy) = (p.0 - x, p.1 - y);
        let (s, c) = a.sin_cos();
        Ok(Local::pt(c * dx + s * dy, -s * dx + c * dy))
    }

    /// The direction `v` (sketch coordinates) in the frame of `body`.
    fn local_dir(&self, body: usize, v: Xy) -> Result<Local, SolverError> {
        let (_, _, a) = self.pose(body)?;
        let (s, c) = a.sin_cos();
        Ok(Local::dir(c * v.0 + s * v.1, -s * v.0 + c * v.1))
    }

    fn pair(a: usize, b: usize) -> BodyPair {
        BodyPair {
            body_a: Some(a),
            body_b: Some(b),
        }
    }

    fn add(&mut self, c: Constraint2D) -> Result<usize, SolverError> {
        Ok(self.system.add_constraint(c)?.id)
    }

    /// Distance `value` between point `p1` of `body1` and point `p2` of `body2`; `signed`
    /// keeps the sign of the distance along the current direction from `p1` to `p2`.
    /// Returns the constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn dist_pt_pt(
        &mut self,
        body1: usize,
        p1: Xy,
        body2: usize,
        p2: Xy,
        value: f64,
        signed: bool,
    ) -> Result<usize, SolverError> {
        let c = Constraint2D::PointPointDistance {
            geom: Self::pair(body1, body2),
            local1: self.local_point(body1, p1)?,
            local2: self.local_point(body2, p2)?,
            value,
            signed,
            dir: Local::dir(p2.0 - p1.0, p2.1 - p1.1),
        };
        self.add(c)
    }

    /// Distance `value` from point `p` of `point_body` to the line through `on` along
    /// `dir` carried by `line_body` (a zero distance holds the point on the line). Returns
    /// the constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn dist_pt_ln(
        &mut self,
        point_body: usize,
        p: Xy,
        line_body: usize,
        on: Xy,
        dir: Xy,
        value: f64,
    ) -> Result<usize, SolverError> {
        let point = self.local_point(point_body, p)?;
        let line1 = self.local_point(line_body, on)?;
        let line2 = self.local_point(line_body, (on.0 + dir.0, on.1 + dir.1))?;
        let geom = Self::pair(point_body, line_body);
        let c = Constraint2D::PointLineDistance {
            geom,
            point,
            point_body,
            line1,
            line1_body: line_body,
            line2,
            line2_body: line_body,
            value,
        };
        self.add(c)
    }

    /// Signed distance `value` from point `p` of `point_body` to the line through `on`
    /// along `dir` carried by `line_body`: positive on the left of `dir`. Returns the
    /// constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn signed_dist_pt_ln(
        &mut self,
        point_body: usize,
        p: Xy,
        line_body: usize,
        on: Xy,
        dir: Xy,
        value: f64,
    ) -> Result<usize, SolverError> {
        let c = Constraint2D::SignedPointLineDistance {
            geom: Self::pair(point_body, line_body),
            point: self.local_point(point_body, p)?,
            line1: self.local_point(line_body, on)?,
            line2: self.local_point(line_body, (on.0 + dir.0, on.1 + dir.1))?,
            value,
        };
        self.add(c)
    }

    /// An angle constraint between vector `v1` of `body1` and vector `v2` of `body2` of type
    /// `ty` (0 the unsigned angle, 1 the same with `v2` reversed, 2 either sense, 3 the
    /// directed angle), value `angle` (radians) and mode `mode` (0 equal, 1 at most, 2 at
    /// least); see [`crate::angle`]. Returns the constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    #[allow(clippy::too_many_arguments)]
    pub fn ang_vec_vec(
        &mut self,
        body1: usize,
        v1: Xy,
        body2: usize,
        v2: Xy,
        ty: u8,
        angle: f64,
        mode: u8,
    ) -> Result<usize, SolverError> {
        let geom = Self::pair(body1, body2);
        let dir1 = self.local_dir(body1, v1)?;
        let dir2 = self.local_dir(body2, v2)?;
        self.add(Constraint2D::angle(geom, dir1, dir2, ty, angle, mode))
    }

    /// Point `p` of `point_body` held on the circle of `circle` (centred on that body's
    /// origin). Returns the constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn mate_pt_cir(
        &mut self,
        point_body: usize,
        p: Xy,
        circle: usize,
    ) -> Result<usize, SolverError> {
        let c = Constraint2D::PointOnCircle {
            geom: Self::pair(point_body, circle),
            point: self.local_point(point_body, p)?,
        };
        self.add(c)
    }

    /// Makes the distance `handle` an at-most or at-least distance, or an equal one again
    /// (see [`ConstraintSystem::set_distance_mode`]).
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown handle or one that is not an unsigned
    /// distance.
    pub fn set_distance_mode(
        &mut self,
        handle: usize,
        mode: DistanceMode,
    ) -> Result<(), SolverError> {
        self.system.set_distance_mode(handle, mode)
    }

    /// Equal radii of two circle bodies. Returns the constraint handle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn equal_cir_cir(&mut self, circle1: usize, circle2: usize) -> Result<usize, SolverError> {
        self.add(Constraint2D::EqualRadii {
            geom: Self::pair(circle1, circle2),
        })
    }

    /// Sets the value of constraint `handle`.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown handle.
    pub fn change_value(&mut self, handle: usize, value: f64) -> Result<(), SolverError> {
        self.system.set_value(handle, value)
    }

    /// Removes constraint `handle`.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown handle.
    pub fn remove(&mut self, handle: usize) -> Result<(), SolverError> {
        self.system.remove_constraint(handle)
    }

    /// Moves the new or changed constraint `handle` in with the least-motion solve at the
    /// sketch tolerance (disturbance tolerance 0.0002, poses restored after a disturbance
    /// test). A constraint the solve reports redundant, or an inconsistent one that the
    /// others already imply, is over-constrained.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown handle.
    pub fn solve_new(&mut self, handle: usize) -> Result<SolveOutcome, SolverError> {
        self.system
            .handle(handle)
            .ok_or(SolverError::InvalidHandle)?;
        self.system
            .set_tolerances(SKETCH_SOLVE_TOLERANCE, SKETCH_SOLVE_TOLERANCE);
        // What changed since the last build is built again first. A constraint already
        // met then goes through the redundancy check and moves nothing; an unmet one is
        // moved in by the minimum-movement solve.
        self.system.rebuild();
        let status = if self.system.check_constraint(handle) == ConstraintStatus::Solved {
            self.system
                .least_motion_solve(Some(handle), DISTURBANCE_TOLERANCE, true)
        } else {
            self.system
                .min_movement_solve(handle)
                .unwrap_or(ConstraintStatus::Failed)
        };
        let (lin, ang) = SKETCH_RESTORED_TOLERANCES;
        self.system.set_tolerances(lin, ang);
        Ok(if status.is_success() {
            SolveOutcome::Solved
        } else if status == ConstraintStatus::Redundant
            || (status == ConstraintStatus::Inconsistent && self.system.is_implied(handle)?)
        {
            SolveOutcome::OverConstrained
        } else {
            SolveOutcome::Failed(status)
        })
    }

    /// Drags `body` by `shift` at the sketch tolerance while the rest of the system follows;
    /// false, with every body where it was, when the constraints do not let it go there.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn drag(&mut self, body: usize, shift: Xy) -> Result<bool, SolverError> {
        let (x, y, angle) = self.pose(body)?;
        self.system
            .set_tolerances(SKETCH_SOLVE_TOLERANCE, SKETCH_SOLVE_TOLERANCE);
        let held = self.system.clone();
        let moved = self
            .system
            .drag(body, (x + shift.0, y + shift.1, angle))
            .is_ok();
        if !moved {
            self.system = held;
        }
        let (lin, ang) = SKETCH_RESTORED_TOLERANCES;
        self.system.set_tolerances(lin, ang);
        Ok(moved)
    }

    /// The position of `body`'s frame origin and its angle.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn body_pose(&self, body: usize) -> Result<(f64, f64, f64), SolverError> {
        self.pose(body)
    }

    /// The point `local` of `body` in sketch coordinates.
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown body.
    pub fn global_point(&self, body: usize, local: Xy) -> Result<Xy, SolverError> {
        let (x, y, a) = self.pose(body)?;
        let (s, c) = a.sin_cos();
        Ok((x + c * local.0 - s * local.1, y + s * local.0 + c * local.1))
    }

    /// The radius of circle `body`.
    #[must_use]
    pub fn radius(&self, body: usize) -> Option<f64> {
        self.system.radius(body)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOL: f64 = 1e-6;

    fn near(a: Xy, b: Xy) -> bool {
        (a.0 - b.0).hypot(a.1 - b.1) <= TOL
    }

    #[test]
    fn local_coordinates_follow_the_body_frame() {
        let mut s = SketchSolverInterface::new();
        let b = s.create_rbody((1.0, 2.0), std::f64::consts::FRAC_PI_2);
        let l = s.local_point(b, (1.0, 3.0)).expect("local");
        assert!((l.x - 1.0).abs() <= TOL && l.y.abs() <= TOL);
        assert!(near(
            s.global_point(b, (l.x, l.y)).expect("global"),
            (1.0, 3.0)
        ));
    }

    #[test]
    fn a_new_distance_moves_the_free_point_and_a_repeat_is_over_constrained() {
        let mut s = SketchSolverInterface::new();
        let a = s.create_rbody((0.0, 0.0), 0.0);
        s.ground(a).expect("ground");
        let b = s.create_rbody((3.0, 0.0), 0.0);
        let h = s
            .dist_pt_pt(a, (0.0, 0.0), b, (3.0, 0.0), 5.0, false)
            .expect("distance");
        assert_eq!(s.solve_new(h).expect("solve"), SolveOutcome::Solved);
        let (x, y, _) = s.body_pose(b).expect("pose");
        assert!((x.hypot(y) - 5.0).abs() <= TOL);
        let again = s
            .dist_pt_pt(a, (0.0, 0.0), b, (x, y), 5.0, false)
            .expect("again");
        assert_eq!(
            s.solve_new(again).expect("solve"),
            SolveOutcome::OverConstrained
        );
    }

    #[test]
    fn a_parallel_to_a_grounded_axis_turns_the_line() {
        let mut s = SketchSolverInterface::new();
        let axis = s.create_rbody((0.0, 0.0), 0.0);
        s.ground(axis).expect("ground");
        let line = s.create_rbody((0.0, 0.0), 0.2);
        let dir = (0.2f64.cos(), 0.2f64.sin());
        let h = s
            .ang_vec_vec(line, dir, axis, (1.0, 0.0), 2, 0.0, 0)
            .expect("parallel");
        assert_eq!(s.solve_new(h).expect("solve"), SolveOutcome::Solved);
        let (_, _, a) = s.body_pose(line).expect("pose");
        assert!(a.sin().abs() <= TOL);
    }

    #[test]
    fn a_triangle_side_no_triangle_can_have_fails() {
        let mut s = SketchSolverInterface::new();
        let a = s.create_rbody((0.0, 0.0), 0.0);
        let b = s.create_rbody((3.0, 0.0), 0.0);
        let c = s.create_rbody((3.0, 4.0), 0.0);
        for (p, pa, q, qa, v) in [
            (a, (0.0, 0.0), b, (3.0, 0.0), 3.0),
            (b, (3.0, 0.0), c, (3.0, 4.0), 4.0),
        ] {
            let h = s.dist_pt_pt(p, pa, q, qa, v, false).expect("side");
            assert_eq!(s.solve_new(h).expect("solve"), SolveOutcome::Solved);
        }
        let ca = s
            .dist_pt_pt(c, (3.0, 4.0), a, (0.0, 0.0), 5.0, false)
            .expect("CA");
        assert_eq!(s.solve_new(ca).expect("solve"), SolveOutcome::Solved);
        s.change_value(ca, 8.0).expect("value");
        let outcome = s.solve_new(ca).expect("solve");
        assert!(matches!(outcome, SolveOutcome::Failed(_)), "{outcome:?}");
    }

    #[test]
    fn equal_circles_share_the_radius() {
        let mut s = SketchSolverInterface::new();
        let c1 = s.variable_circle((0.0, 0.0), 1.0).expect("c1");
        s.set_invariable(c1, true).expect("fix c1");
        let c2 = s.variable_circle((5.0, 0.0), 2.0).expect("c2");
        let h = s.equal_cir_cir(c1, c2).expect("equal");
        assert_eq!(s.solve_new(h).expect("solve"), SolveOutcome::Solved);
        assert!((s.radius(c2).expect("r2") - 1.0).abs() <= TOL);
    }
}
