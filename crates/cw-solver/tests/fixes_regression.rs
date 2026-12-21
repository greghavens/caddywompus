//! Regression tests for the review-fix behaviours committed into `cw-solver`
//! (F5: per-entry-point solve phase transitions and the abort boundary; F10:
//! strict angle predicates, wrapped `AngleVecVec` residual and finite
//! differences, Fixed-preserving freedom removals).
//!
//! These verify the committed source through the crate's public surface; the
//! ignored pins in `uncertain_pins.rs` / `uncertain_gaps.rs` cover the
//! Fusion-unknown conventions registered in `UNCERTAIN.md`.

use cw_solver::constraints::{pose_fn, Constraint2D, GeomPair, Local};
use cw_solver::rigid::{DofMode, RigidBody};
use cw_solver::tol::VcsMathTol;
use cw_solver::{ConStatus, SketchConstraintSolver, SolvePhase, VcssSystem};

fn dist(value: f64) -> Constraint2D {
    Constraint2D::DistPtPt {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        value,
        signed: false,
        dir: Local::pt(1.0, 0.0),
    }
}

fn angle_vecvec(value: f64) -> Constraint2D {
    Constraint2D::AngleVecVec {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        dir1: Local::dir(1.0, 0.0),
        dir2: Local::dir(1.0, 0.0),
        value,
    }
}

/// Two free bodies at distance 5 plus one distance constraint: already satisfied.
fn satisfied_solver() -> SketchConstraintSolver {
    let mut s = SketchConstraintSolver::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.add_constraint(dist(5.0)).unwrap();
    s
}

/// Same, but with an unsatisfiable (negative) distance; also returns the handle id.
fn unsatisfiable_solver() -> (SketchConstraintSolver, usize) {
    let mut s = SketchConstraintSolver::new();
    let h = {
        let sys = s.system_mut();
        sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        sys.add_constraint(dist(-5.0)).unwrap()
    };
    (s, h.id)
}

// ----------------------------------------------------------------------- F5

/// F5: the single-constraint success path is entry → epilogue and ends CLEAN.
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
    assert!(s.is_constraint_met());
}

/// F5: a failed single-constraint solve passes the verified abort boundary —
/// status re-set `(1,0,0)`, transaction aborted, sketch graph cleared (modelled
/// as: derived constraint statuses reset) — and the epilogue always ends CLEAN.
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
    // The modelled graph clear resets the derived statuses; the constraint is
    // not met and stays in the failure list.
    assert!(!s.is_constraint_met());
    assert_eq!(s.failed_constraints().len(), 1);
    assert_eq!(s.system().handle(hid).unwrap().status, ConStatus::Unsolved);
    // Bodies and constraints stay in place (pose rollback is library-internal,
    // U-SOL-1).
    assert!(s.system().body(0).is_some());
    assert!(s.system().body(1).is_some());
}

/// F5: the constraint overload has its own verified sequence — entry → entered
/// → epilogue — with no abort site.
#[test]
fn f5_multi_cons_paths_have_no_abort_boundary() {
    let mut ok = satisfied_solver();
    assert!(ok.solve_with_multi_cons());
    assert_eq!(
        ok.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(ok.phase(), SolvePhase::CLEAN);

    // Failure reaches the epilogue unchanged: no second (1,0,0) re-set.
    let (mut bad, _) = unsatisfiable_solver();
    assert!(!bad.solve_with_multi_cons());
    assert_eq!(
        bad.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_ne!(bad.error_code(), 0);
    assert!(!bad.error_message().is_empty());
}

/// F5: each entry point clears the recorded transition sequence on entry.
#[test]
fn f5_transitions_reset_per_solve_call() {
    let mut s = satisfied_solver();
    assert!(s.solve());
    assert!(s.solve_with_multi_cons());
    // The multi-cons call replaced the recorded sequence of the previous solve.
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

/// F10: the `AngleVecVec` residual takes the short way across the branch cut —
/// orientations a full turn apart are the same angle.
#[test]
fn f10_angle_residual_wraps_across_the_branch_cut() {
    let mut bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    bs[1].angle = 3.0 * std::f64::consts::FRAC_PI_4; // d2 at +3π/4
    let c = angle_vecvec(-3.0 * std::f64::consts::FRAC_PI_4); // target -3π/4 ≡ +5π/4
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
/// the convergence check (max |residual| < linTol) could never pass here — the
/// residual would sit at ~-2π even though the constraint is satisfiable — so
/// this solve fails without the wrap fix and succeeds with it.
#[test]
fn f10_solver_converges_across_the_branch_cut() {
    let mut s = VcssSystem::new();
    let mut grounded = RigidBody::new(0, 0.0, 0.0, 0.0);
    grounded.set_grounded(true);
    s.add_body(grounded);
    s.add_body(RigidBody::new(1, 1.0, 0.0, -3.0));
    s.add_constraint(angle_vecvec(3.0)).unwrap();

    assert!(s.solve().is_ok());
    assert!(s.is_constraint_met());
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
    let t = VcsMathTol::default();
    let tol = t.ang_tol();
    let pi = std::f64::consts::PI;

    // angle0: period 2π.
    assert!(t.angle0(0.0));
    assert!(t.angle0(2.0 * pi));
    assert!(t.angle0(-2.0 * pi));
    assert!(!t.angle0(tol));
    assert!(t.angle0(tol * 0.5));
    assert!(!t.angle0(pi));

    // angle90: period π/2; 0 and π are multiples.
    assert!(t.angle90(0.0));
    assert!(t.angle90(pi / 2.0));
    assert!(t.angle90(pi));
    assert!(t.angle90(-pi / 2.0));
    assert!(!t.angle90(tol));
    assert!(t.angle90(std::f64::consts::FRAC_PI_2));
    assert!(!t.angle90(pi / 4.0));

    // angle0Or180: period π.
    assert!(t.angle0_or_180(0.0));
    assert!(t.angle0_or_180(pi));
    assert!(t.angle0_or_180(-pi));
    assert!(!t.angle0_or_180(tol));
    assert!(t.angle0_or_180(-tol * 0.5));
    assert!(!t.angle0_or_180(pi / 2.0));

    // is_equal is strict at the boundary too.
    assert!(!t.is_equal(0.0, tol, true));
    assert!(t.is_equal(0.0, tol * 0.5, true));
}

/// F10: freedom removals preserve a Fixed body — removals accumulate but never
/// give DOF back.
#[test]
fn f10_freedom_removals_keep_a_fixed_body_fixed() {
    let mut b = RigidBody::new(0, 1.0, 2.0, 0.5);
    b.set_dof_mode(DofMode::Fixed);
    b.remove_rotation_freedom();
    b.remove_translation_freedom();
    let st = b.state();
    assert_eq!(st.n_dof, 0);
    assert_eq!(st.n_rdof, 0);
    assert_eq!(st.n_tdof, 0);
    assert!(b.dof_vars().is_empty());

    // Removals accumulate from Full: rotation first, then translation fixes it.
    let mut c = RigidBody::new(1, 0.0, 0.0, 0.0);
    assert_eq!(c.state().n_dof, 3);
    c.remove_rotation_freedom();
    assert_eq!(c.state().n_rdof, 0);
    assert_eq!(c.state().n_tdof, 2);
    c.remove_translation_freedom();
    assert_eq!(c.state().n_dof, 0);
    // A later removal on the fixed body changes nothing.
    c.remove_rotation_freedom();
    assert_eq!(c.state().n_dof, 0);
}
