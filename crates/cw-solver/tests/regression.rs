//! Regression tests through the public surface: per-entry-point solve phase
//! transitions, strict angle predicates, the wrapped `DirectionAngle` residual, the
//! body freedom locks, the wrapper error reporting, the journal and the least-motion
//! entries.

use cw_solver::constraints::{BodyPair, Constraint2D, Local, pose_fn};
use cw_solver::rigid::RigidBody;
use cw_solver::tol::Tolerances;
use cw_solver::{
    AssemblySolveBridge, ConstraintStatus, ConstraintSystem, JournalArg, RecordKind,
    SketchSolveBridge, SolvePhase,
};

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

fn direction_angle(value: f64) -> Constraint2D {
    Constraint2D::DirectionAngle {
        geom: BodyPair {
            body_a: Some(0),
            body_b: Some(1),
        },
        dir1: Local::dir(1.0, 0.0),
        dir2: Local::dir(1.0, 0.0),
        value,
    }
}

/// Two free bodies at distance 5 plus one distance constraint: already satisfied.
fn satisfied_solver() -> SketchSolveBridge {
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.add_constraint(dist(5.0)).unwrap();
    s
}

/// Two grounded bodies 5 apart held at a distance of 10; also returns the handle id.
fn unsatisfiable_solver() -> (SketchSolveBridge, usize) {
    let mut s = SketchSolveBridge::new();
    let h = {
        let sys = s.system_mut();
        let mut a = RigidBody::new(0, 0.0, 0.0, 0.0);
        a.set_grounded(true);
        let mut b = RigidBody::new(1, 3.0, 4.0, 0.0);
        b.set_grounded(true);
        sys.add_body(a);
        sys.add_body(b);
        sys.add_constraint(dist(10.0)).unwrap()
    };
    (s, h.id)
}

/// Same as [`satisfied_solver`], also returning the constraint handle id.
fn satisfied_solver_with_handle() -> (SketchSolveBridge, usize) {
    let mut s = SketchSolveBridge::new();
    let h = {
        let sys = s.system_mut();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        sys.add_constraint(dist(5.0)).unwrap()
    };
    (s, h.id)
}

/// The single-constraint success path ends at the CLEAN phase (recorded
/// transitions: entry → CLEAN).
#[test]
fn single_cons_success_ends_at_clean() {
    let mut s = satisfied_solver();
    assert!(s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(s.error_code(), 0);
    assert!(s.all_constraints_met());
}

/// A failed solve ends at CLEAN with the error recorded, the poses kept and the unmet
/// constraint marked inconsistent.
#[test]
fn single_cons_failure_ends_at_clean() {
    let (mut s, hid) = unsatisfiable_solver();
    assert!(!s.solve());
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_ne!(s.error_code(), 0);
    assert!(!s.error_message().is_empty());
    assert!(!s.all_constraints_met());
    assert_eq!(s.unmet_constraints().len(), 1);
    assert_eq!(s.rejected_constraints(), &[hid]);
    assert_eq!(
        s.system().handle(hid).unwrap().status,
        ConstraintStatus::Inconsistent
    );
    let b1 = s.system().body(1).unwrap();
    assert_eq!((b1.x, b1.y), (3.0, 4.0));
}

/// The constraint-set entry has its own recorded sequence — entry → entered → CLEAN —
/// and every exit of this entry ends at CLEAN.
#[test]
fn constraint_set_paths_end_at_clean() {
    let mut ok = satisfied_solver();
    assert!(ok.solve_subset(&[]));
    assert_eq!(
        ok.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(ok.phase(), SolvePhase::CLEAN);

    // Failure ends at CLEAN too.
    let (mut bad, _) = unsatisfiable_solver();
    assert!(!bad.solve_subset(&[]));
    assert_eq!(
        bad.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_ne!(bad.error_code(), 0);
    assert!(!bad.error_message().is_empty());
}

/// An unknown handle in the constraint set fails the entry before the solve, with
/// error code 0.
#[test]
fn constraint_set_fails_closed_on_unknown_handles() {
    let (mut ok, h) = satisfied_solver_with_handle();
    assert!(ok.solve_subset(&[h]));
    assert_eq!(
        ok.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(ok.error_code(), 0);

    let mut bad = satisfied_solver();
    assert!(!bad.solve_subset(&[99]));
    assert_eq!(
        bad.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(bad.error_code(), 0);
    assert_eq!(bad.error_key(), "SolvingFailed");
    assert!(!bad.error_message().is_empty());
}

/// Each entry point clears the recorded transition sequence on entry.
#[test]
fn transitions_reset_per_solve_call() {
    let mut s = satisfied_solver();
    assert!(s.solve());
    assert!(s.solve_subset(&[]));
    // The subset call replaced the recorded sequence of the previous solve.
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert!(s.solve());
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
}

/// The `DirectionAngle` residual compares the unsigned angle between the directions
/// with the magnitude of the target: a turn of +3π/4 meets a target of -3π/4, and the
/// residual takes the short way across the branch cut.
#[test]
fn angle_residual_ignores_the_sense_and_wraps() {
    let mut bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    bs[1].angle = 3.0 * std::f64::consts::FRAC_PI_4;
    let radii = vec![0.0, 0.0];
    let mut out = Vec::new();
    direction_angle(-3.0 * std::f64::consts::FRAC_PI_4).residuals(
        0,
        pose_fn(&bs, &radii),
        &mut out,
    );
    assert!(out[0].abs() < 1e-12, "residual {}", out[0]);
    // A target of 5π/4 normalises to -3π/4: met as well.
    direction_angle(5.0 * std::f64::consts::FRAC_PI_4).residuals(0, pose_fn(&bs, &radii), &mut out);
    assert!(out[0].abs() < 1e-12, "residual {}", out[0]);
    // A target of π/4 leaves π/2 to go.
    direction_angle(std::f64::consts::FRAC_PI_4).residuals(0, pose_fn(&bs, &radii), &mut out);
    assert!(
        (out[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-12,
        "residual {}",
        out[0]
    );
}

/// The solver converges across the branch cut.
#[test]
fn solver_converges_across_the_branch_cut() {
    let mut s = ConstraintSystem::new();
    let mut grounded = RigidBody::new(0, 0.0, 0.0, 0.0);
    grounded.set_grounded(true);
    s.add_body(grounded);
    s.add_body(RigidBody::new(1, 1.0, 0.0, -2.5));
    s.add_constraint(direction_angle(3.0)).unwrap();

    assert!(s.solve().is_ok());
    assert!(s.all_constraints_met());
    // The final orientation is ±3 modulo a full turn (the sense does not matter).
    let two_pi = 2.0 * std::f64::consts::PI;
    let a = s.body(1).unwrap().angle;
    let near = |t: f64| {
        let d = (a - t).rem_euclid(two_pi);
        d < 1e-6 || (two_pi - d) < 1e-6
    };
    assert!(near(3.0) || near(-3.0), "angle {a}");
}

/// The angle predicates are strict at both boundaries — exactly ±tol away
/// from a multiple of the period is rejected. Boundary inputs keep the fmod
/// remainder exactly representable (the tolerance itself as the angle).
#[test]
fn strict_angle_predicates_through_public_tol() {
    let t = Tolerances::default();
    let tol = t.angular_tolerance();
    let pi = std::f64::consts::PI;

    // is_zero_angle: period 2π.
    assert!(t.is_zero_angle(0.0));
    assert!(t.is_zero_angle(2.0 * pi));
    assert!(t.is_zero_angle(-2.0 * pi));
    assert!(!t.is_zero_angle(tol));
    assert!(t.is_zero_angle(tol * 0.5));
    assert!(!t.is_zero_angle(pi));

    // is_right_angle_multiple: period π/2; 0 and π are multiples.
    assert!(t.is_right_angle_multiple(0.0));
    assert!(t.is_right_angle_multiple(pi / 2.0));
    assert!(t.is_right_angle_multiple(pi));
    assert!(t.is_right_angle_multiple(-pi / 2.0));
    assert!(!t.is_right_angle_multiple(tol));
    assert!(t.is_right_angle_multiple(std::f64::consts::FRAC_PI_2));
    assert!(!t.is_right_angle_multiple(pi / 4.0));

    // is_zero_or_half_turn: period π.
    assert!(t.is_zero_or_half_turn(0.0));
    assert!(t.is_zero_or_half_turn(pi));
    assert!(t.is_zero_or_half_turn(-pi));
    assert!(!t.is_zero_or_half_turn(tol));
    assert!(t.is_zero_or_half_turn(-tol * 0.5));
    assert!(!t.is_zero_or_half_turn(pi / 2.0));

    // approx_eq is strict at the boundary too.
    assert!(!t.approx_eq(0.0, tol, true));
    assert!(t.approx_eq(0.0, tol * 0.5, true));
}

/// The rotation lock is a flag nothing clears; translation is locked against a reference
/// body by a hidden coincidence.
#[test]
fn body_locks() {
    let mut c = RigidBody::new(1, 0.0, 0.0, 0.0);
    assert_eq!(c.state().dof, 3);
    c.lock_rotation();
    assert_eq!(c.state().rotation_dof, 0);
    assert_eq!(c.state().translation_dof, 2);
    c.save_pose();
    assert!(c.restore_saved_dof());
    assert_eq!(c.state().rotation_dof, 0);

    let mut s = ConstraintSystem::new();
    let mut anchor = RigidBody::new(0, 4.0, 1.0, 0.0);
    anchor.set_grounded(true);
    s.add_body(anchor);
    s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
    s.lock_translation(1, Some(0)).unwrap();
    s.solve().unwrap();
    let b = s.body(1).unwrap();
    assert!((b.x - 4.0).abs() < 1e-9 && (b.y - 1.0).abs() < 1e-9);
    assert_eq!(
        s.lock_translation(7, Some(0)),
        Err(cw_solver::SolverError::InvalidHandle)
    );
}

/// The drag path updates the error code and the message together — an invalid
/// body sets both, a successful drag clears both.
#[test]
fn drag_updates_code_and_message_together() {
    let mut s = SketchSolveBridge::new();
    {
        let sys = s.system_mut();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    }
    // Invalid body: code and message are updated together.
    assert!(!s.drag(99, (0.0, 0.0, 0.0)));
    assert_eq!(s.error_code(), 0);
    assert_eq!(s.error_key(), "SolvingFailed");
    assert!(!s.error_message().is_empty());
    // A successful drag clears both.
    assert!(s.drag(1, (5.0, 6.0, 0.0)));
    assert_eq!(s.error_key(), "");
    assert!(s.error_message().is_empty());
}

/// The transcript journals structured records — mutations (add_constraint) are
/// recorded when journaling is on, with the handle identity and the variant name.
#[test]
fn transcript_records_mutations_and_arguments() {
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.set_journaling(true);
    let h = sys.add_constraint(dist(5.0)).unwrap();
    sys.set_value(h.id, 6.0).unwrap();
    let t = sys.transcript();
    assert!(
        t.iter().any(|e| e.starts_with("add_constraint")
            && e.contains(&format!("handle={}", h.id))
            && e.contains("PointPointDistance")),
        "{t:?}"
    );
    assert!(
        t.iter()
            .any(|e| e.starts_with("set_value") && e.contains("value=6")),
        "{t:?}"
    );
}

/// A small correction (below the disturbance tolerance) is still made.
#[test]
fn a_sub_tolerance_correction_is_kept() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let delta = 1e-4;
    let h = s.add_constraint(dist(5.0 + delta)).unwrap();
    assert_eq!(
        s.least_motion_solve(Some(h.id), 0.0002, true),
        ConstraintStatus::Solved
    );
    let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
    let d = (b1.x - b0.x).hypot(b1.y - b0.y);
    assert!((d - (5.0 + delta)).abs() < 1e-5, "distance {d}");
}

/// The least-motion solve reports the moved bodies; a failed one moves none.
#[test]
fn least_motion_reports_changes_from_the_committed_pose() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = s.add_constraint(dist(6.0)).unwrap();
    assert!(s.least_motion_solve(Some(h.id), 0.0002, true).is_success());
    assert!(!s.moved_bodies().is_empty());

    let (mut bad, hb) = unsatisfiable_solver();
    let sys = bad.system_mut();
    assert_eq!(
        sys.least_motion_solve(Some(hb), 0.0002, true),
        ConstraintStatus::Inconsistent
    );
    assert!(sys.moved_bodies().is_empty());
}

/// The least-motion begin record carries every input in order.
#[test]
fn least_motion_begin_record_carries_every_input() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_constraint(dist(5.0)).unwrap();
    s.set_journaling(true);
    let _ = s.least_motion_solve_with(Some(0), &[1], 0, true, false, 0.0002, false);
    let t = s.transcript();
    let begin = t
        .iter()
        .find(|r| r.call == "least_motion_solve" && r.kind == RecordKind::Begin)
        .unwrap();
    assert_eq!(
        begin.args,
        vec![
            JournalArg::Handle(0),
            JournalArg::Body(1),
            JournalArg::Integer(0),
            JournalArg::Flag(true),
            JournalArg::Null,
            JournalArg::Number(0.0002),
            JournalArg::Flag(false),
        ]
    );
    assert!(
        begin.line().starts_with("least_motion_solve("),
        "{}",
        begin.line()
    );
}

/// The assembly wrapper forwards the equal-constraints variant with every input.
#[test]
fn bridge_forwards_the_equal_variant() {
    let mut bridge = AssemblySolveBridge::new();
    {
        let sys = bridge.system_mut().unwrap();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        sys.add_constraint(dist(5.0)).unwrap();
        sys.add_constraint(dist(5.0)).unwrap();
        sys.set_journaling(true);
    }
    let out = bridge
        .least_motion_solve_equal_with([Some(0), Some(1)], &[], 0, true, true, 0.0002, false)
        .unwrap();
    assert!(
        out.status == ConstraintStatus::Redundant || out.status.is_success(),
        "{out:?}"
    );
    let t = bridge.system().unwrap().transcript();
    let begin = t
        .iter()
        .find(|r| r.call == "least_motion_solve_equal" && r.kind == RecordKind::Begin)
        .unwrap();
    assert_eq!(
        begin.args,
        vec![
            JournalArg::Handle(0),
            JournalArg::Handle(1),
            JournalArg::Integer(0),
            JournalArg::Flag(true),
            JournalArg::Output,
            JournalArg::Output,
            JournalArg::Number(0.0002),
            JournalArg::Flag(false),
        ]
    );
}
