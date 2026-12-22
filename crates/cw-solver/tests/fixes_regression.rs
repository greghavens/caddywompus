//! Regression tests for the review-fix behaviours committed into `cw-solver`
//! (F5: per-entry-point solve phase transitions and the abort boundary; F10:
//! strict angle predicates, wrapped `DirectionAngle` residual and finite
//! differences, Fixed-preserving freedom removals).
//!
//! These verify the committed source through the crate's public surface; the
//! ignored pins in `uncertain_pins.rs` / `uncertain_gaps.rs` cover the
//! Fusion-unknown conventions registered in `UNCERTAIN.md`.

use cw_solver::constraints::{BodyPair, Constraint2D, Local, pose_fn};
use cw_solver::rigid::{DofMode, RigidBody};
use cw_solver::tol::Tolerances;
use cw_solver::{
    AssemblySolveBridge, ConstraintStatus, ConstraintSystem, SketchSolveBridge, SolvePhase,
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

/// Same, but with an unsatisfiable (negative) distance; also returns the handle id.
fn unsatisfiable_solver() -> (SketchSolveBridge, usize) {
    let mut s = SketchSolveBridge::new();
    let h = {
        let sys = s.system_mut();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        sys.add_constraint(dist(-5.0)).unwrap()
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

// ----------------------------------------------------------------------- F5

/// F5: the single-constraint success path ends at the CLEAN phase (recorded
/// transitions: entry → CLEAN).
#[test]
fn f5_single_cons_success_ends_at_clean() {
    let mut s = satisfied_solver();
    assert!(s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::CLEAN]
    );
    assert_eq!(s.error_code(), 0);
    assert!(s.all_constraints_met());
}

/// F5: a failed single-constraint solve aborts: the crate's recorded abort
/// outcome re-sets the phase `(1,0,0)` and resets the derived constraint
/// statuses — every exit ends CLEAN.
#[test]
fn f5_single_cons_failure_passes_abort_boundary_then_epilogue() {
    let (mut s, hid) = unsatisfiable_solver();
    assert!(!s.solve());
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTRY, SolvePhase::CLEAN]
    );
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_ne!(s.error_code(), 0);
    assert!(!s.error_message().is_empty());
    // The crate's recorded failure outcome resets the derived statuses; the
    // constraint is not met and stays in the failure list.
    assert!(!s.all_constraints_met());
    assert_eq!(s.unmet_constraints().len(), 1);
    assert_eq!(
        s.system().handle(hid).unwrap().status,
        ConstraintStatus::Unsolved
    );
    // Bodies and constraints stay in place: no pose rollback (U-SOL-1); this
    // crate keeps bodies at the system layer.
    assert!(s.system().body(0).is_some());
    assert!(s.system().body(1).is_some());
}

/// F5: the constraint overload has its own recorded sequence — entry → entered
/// → CLEAN — with no abort-boundary re-set, and every exit of this entry ends
/// at CLEAN.
#[test]
fn f5_subset_paths_have_no_abort_boundary() {
    let mut ok = satisfied_solver();
    assert!(ok.solve_subset(&[]));
    assert_eq!(
        ok.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(ok.phase(), SolvePhase::CLEAN);

    // Failure ends at CLEAN: no second (1,0,0) re-set.
    let (mut bad, _) = unsatisfiable_solver();
    assert!(!bad.solve_subset(&[]));
    assert_eq!(
        bad.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_ne!(bad.error_code(), 0);
    assert!(!bad.error_message().is_empty());
}

/// F5: in the crate's model the constraint set runs the solve over the whole
/// system, like the empty set (the reference set handling is unverified,
/// U-SOL-1), and the crate's handle-validation convention fails closed on an
/// unknown handle: the entry returns false with a recorded error naming the
/// missing handle; no solve runs.
#[test]
fn f5_subset_fails_closed_on_unknown_handles() {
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
    assert_ne!(bad.error_code(), 0);
    assert!(bad.error_message().contains("99"));
}

/// F5: each entry point clears the recorded transition sequence on entry.
#[test]
fn f5_transitions_reset_per_solve_call() {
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
        &[SolvePhase::ENTRY, SolvePhase::CLEAN]
    );
}

// ---------------------------------------------------------------------- F10

/// F10: the `DirectionAngle` residual takes the short way across the branch cut —
/// orientations a full turn apart are the same angle.
#[test]
fn f10_angle_residual_wraps_across_the_branch_cut() {
    let mut bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    bs[1].angle = 3.0 * std::f64::consts::FRAC_PI_4; // d2 at +3π/4
    let c = direction_angle(-3.0 * std::f64::consts::FRAC_PI_4); // target -3π/4 ≡ +5π/4
    let radii = vec![0.0, 0.0];
    let mut out = Vec::new();
    c.residuals(0, pose_fn(&bs, &radii), &mut out);
    // 3π/4 - (-3π/4) = 3π/2 unwrapped; the wrapped representative is -π/2.
    assert!(
        (out[0] + std::f64::consts::FRAC_PI_2).abs() < 1e-12,
        "residual {}",
        out[0]
    );
}

/// F10: the solver converges across the branch cut. With an unwrapped residual
/// the convergence check (max |residual| < linear_tolerance) could never pass here — the
/// residual would sit at ~-2π even though the constraint is satisfiable — so
/// this solve fails without the wrap fix and succeeds with it.
#[test]
fn f10_solver_converges_across_the_branch_cut() {
    let mut s = ConstraintSystem::new();
    let mut grounded = RigidBody::new(0, 0.0, 0.0, 0.0);
    grounded.set_grounded(true);
    s.add_body(grounded);
    s.add_body(RigidBody::new(1, 1.0, 0.0, -3.0));
    s.add_constraint(direction_angle(3.0)).unwrap();

    assert!(s.solve().is_ok());
    assert!(s.all_constraints_met());
    // The final orientation is equivalent to the target modulo a full turn.
    let two_pi = 2.0 * std::f64::consts::PI;
    let diff = (s.body(1).unwrap().angle - 3.0).rem_euclid(two_pi);
    assert!(diff.abs() < 1e-6 || (two_pi - diff).abs() < 1e-6);
}

/// F10: the angle predicates are strict at both boundaries — exactly ±tol away
/// from a multiple of the period is rejected. Boundary inputs keep the fmod
/// remainder exactly representable (the tolerance itself as the angle).
#[test]
fn f10_strict_angle_predicates_through_public_tol() {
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

/// F10: freedom removals preserve a Fixed body — removals accumulate but never
/// give DOF back.
#[test]
fn f10_freedom_removals_keep_a_fixed_body_fixed() {
    let mut b = RigidBody::new(0, 1.0, 2.0, 0.5);
    b.set_dof_mode(DofMode::Fixed);
    b.lock_rotation();
    b.lock_translation();
    let st = b.state();
    assert_eq!(st.dof, 0);
    assert_eq!(st.rotation_dof, 0);
    assert_eq!(st.translation_dof, 0);
    assert!(b.dof_vars().is_empty());

    // Removals accumulate from Full: rotation first, then translation fixes it.
    let mut c = RigidBody::new(1, 0.0, 0.0, 0.0);
    assert_eq!(c.state().dof, 3);
    c.lock_rotation();
    assert_eq!(c.state().rotation_dof, 0);
    assert_eq!(c.state().translation_dof, 2);
    c.lock_translation();
    assert_eq!(c.state().dof, 0);
    // A later removal on the fixed body changes nothing.
    c.lock_rotation();
    assert_eq!(c.state().dof, 0);
}

// ----------------------------------------------------------------------- F8

/// F8: the drag path updates the error code and the message together — an invalid
/// body sets both, a successful drag clears both.
#[test]
fn f8_drag_updates_code_and_message_together() {
    let mut s = SketchSolveBridge::new();
    {
        let sys = s.system_mut();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    }
    // Invalid body: code and message are updated together.
    assert!(!s.drag(99, (0.0, 0.0, 0.0)));
    assert_eq!(s.error_code(), 4);
    assert_eq!(s.error_key(), "InvalidHandle");
    assert!(!s.error_message().is_empty());
    // A successful drag clears both.
    assert!(s.drag(1, (5.0, 6.0, 0.0)));
    assert_eq!(s.error_key(), "Ok");
    assert!(s.error_message().is_empty());
}

/// F8: the transcript journals structured records — mutations (add_constraint) are
/// recorded when journaling is on, with the handle identity and the variant name.
#[test]
fn f8_transcript_records_mutations_and_arguments() {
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
            .any(|e| e.starts_with("change_value") && e.contains("value=6")),
        "{t:?}"
    );
}

// ----------------------------------------------------------------------- F9

/// F9: the disturbance band does not undo a successful correction. The violation
/// needs a sub-tolerance correction; the band would snap every moved body back,
/// reintroducing the violation — the fix discards the band in that case.
#[test]
fn f9_disturbance_band_does_not_undo_a_successful_correction() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let delta = 1e-4; // per-body correction ~delta/2 < the 0.0002 tolerance
    s.add_constraint(dist(5.0 + delta)).unwrap();
    assert!(s.least_motion_solve(0.0002, true));
    let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
    let d = (b1.x - b0.x).hypot(b1.y - b0.y);
    assert!((d - (5.0 + delta)).abs() < 1e-7, "distance {d}");
}

/// F9: the least-motion solve reports changes from the committed pose — a solve
/// that moves bodies tracks them; a failed solve with restore reports none.
#[test]
fn f9_least_motion_reports_changes_from_the_committed_pose() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let delta = 1e-4;
    s.add_constraint(dist(5.0 + delta)).unwrap();
    assert!(s.least_motion_solve(0.0002, true));
    assert!(!s.moved_bodies().is_empty());

    // Unsatisfiable system with restore: the poses return to the committed pose,
    // so no changes are reported.
    let mut bad = ConstraintSystem::new();
    bad.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    bad.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    bad.add_constraint(dist(-5.0)).unwrap();
    assert!(bad.least_motion_solve(0.0002, true));
    assert!(bad.moved_bodies().is_empty());
}

/// F9: both least-motion entries carry the six Rust inputs; the begin journal
/// record writes all six.
#[test]
fn f9_least_motion_begin_record_carries_the_six_inputs() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_constraint(dist(5.0)).unwrap();
    s.set_journaling(true);
    assert!(s.least_motion_solve_with(&[0], &[1], true, &[], 0.0002, false));
    let t = s.transcript();
    assert_eq!(t.len(), 1);
    assert!(t[0].starts_with("min_movement_solve("), "{}", t[0]);
    for key in [
        "new_constraint=0",
        "excluded_bodies=1",
        "check_redundancy=true",
        "disturbed_constraint=none",
        "disturbance_tolerance=0.0002",
        "restore=false",
    ] {
        assert!(t[0].contains(key), "missing {key} in {}", t[0]);
    }
}

/// F9/P-F9: the assembly bridge forwards the equal-constraint variant too (it used
/// to forward only the ordinary variant, so the "both entries" coverage exercised
/// one). The six inputs carry through to the equal entry's begin record, with a
/// nonempty disturbed-constraint handle and restore=false — the shape the ordinary
/// test never exercised.
#[test]
fn f9_bridge_forwards_the_equal_variant_with_the_six_inputs() {
    let mut bridge = AssemblySolveBridge::new();
    {
        let sys = bridge.system_mut().unwrap();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        sys.add_constraint(dist(5.0)).unwrap();
        sys.set_journaling(true);
    }
    assert!(bridge.least_motion_solve_equal_with(&[0], &[1], true, &[0], 0.0002, false));
    let t = bridge.system().unwrap().transcript();
    assert_eq!(t.len(), 1);
    assert!(
        t[0].starts_with("min_movement_solve_for_equal_cons("),
        "{}",
        t[0]
    );
    for key in [
        "new_constraint=0",
        "excluded_bodies=1",
        "check_redundancy=true",
        "disturbed_constraint=0",
        "disturbance_tolerance=0.0002",
        "restore=false",
    ] {
        assert!(t[0].contains(key), "missing {key} in {}", t[0]);
    }
}
