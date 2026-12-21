//! Ignored pin tests for the conventions registered in `UNCERTAIN.md`.
//!
//! Each pin encodes the modelled observable behaviour of one Fusion-unknown
//! convention. They are `#[ignore]`d until the convention is verified against the
//! live solver; run them with `cargo test -p cw-solver -- --ignored`.

use cw_solver::constraints::{Constraint2D, GeomPair, Local, pose_fn};
use cw_solver::rigid::RigidBody;
use cw_solver::tol::VcsMathTol;
use cw_solver::{
    ConStatus, SketchConstraintSolver, SolveErrorCode, SolvePhase, VcssError, VcssSystem,
};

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

fn mate() -> Constraint2D {
    Constraint2D::MatePtPt {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
    }
}

fn angle() -> Constraint2D {
    Constraint2D::AngleVecVec {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        dir1: Local::pt(1.0, 0.0),
        dir2: Local::pt(1.0, 0.0),
        value: 0.0,
    }
}

fn symmetry() -> Constraint2D {
    Constraint2D::SymmetryPtPtLn {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line1_body: 2,
        line2: Local::pt(1.0, 0.0),
        line2_body: 2,
    }
}

/// Two free bodies 5 apart plus one distance constraint.
fn two_body_solver(value: f64) -> SketchConstraintSolver {
    let mut s = SketchConstraintSolver::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.add_constraint(dist(value));
    s
}

/// U-SOL-1: an abort resets the phase triple to (1,0,0) and returns false; the
/// model keeps the system intact (no graph clear, no pose rollback).
#[test]
#[ignore = "U-SOL-1: abort rollback semantics unverified"]
fn pin_abort_resets_phase_and_keeps_system() {
    let mut s = two_body_solver(-5.0); // a negative distance cannot be met
    assert!(!s.solve());
    assert_eq!(s.phase(), SolvePhase::ENTRY);
    assert_ne!(s.error_code(), 0);
    assert!(!s.error_message().is_empty());
    assert!(s.system().body(0).is_some());
    assert!(s.system().body(1).is_some());
    assert_eq!(s.system().failed_constraints().len(), 1);
}

/// U-SOL-2: the convergence report is observable (iterations within the cap,
/// residual within the linear tolerance); a system that cannot converge reports
/// the iteration cap.
#[test]
#[ignore = "U-SOL-2: convergence internals unverified"]
fn pin_convergence_report_shape() {
    let mut s = two_body_solver(10.0);
    let report = s.system_mut().solve().unwrap();
    assert!(report.converged);
    assert!((1..=100).contains(&report.iterations));
    assert!(report.final_residual <= s.system().lin_tol());

    let mut bad = two_body_solver(-5.0);
    match bad.system_mut().solve() {
        Err(VcssError::NonConvergent { iterations }) => assert_eq!(iterations, 100),
        other => panic!("expected NonConvergent, got {other:?}"),
    }
}

/// U-SOL-2: both status-analysis variants use the same count proxy — residual
/// rows touching the body must cover its DOF count.
#[test]
#[ignore = "U-SOL-2: light status analysis proxy unverified"]
fn pin_light_status_analysis_is_count_proxy() {
    let mut s = VcssSystem::new();
    let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
    anchored.set_grounded(true);
    s.add_body(anchored);
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_constraint(mate());
    s.add_constraint(angle());
    s.add_constraint(dist(5.0));
    let full = s.body_constrained_status_analysis(false);
    let light = s.body_constrained_status_analysis(true);
    assert_eq!(full, light);
    assert!(full.iter().all(|st| st.constrained));

    // Under-constrained: the distance alone leaves the free body unconstrained.
    let mut under = VcssSystem::new();
    under.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    under.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    under.add_constraint(dist(5.0));
    let statuses = under.body_constrained_status_analysis(false);
    assert!(!statuses[1].constrained); // 1 row < 3 DOF
}

/// U-SOL-3: the constraint status enum carries the four observable states; a
/// fresh constraint is Unsolved.
#[test]
#[ignore = "U-SOL-3: complete status enum unverified"]
fn pin_status_enum_observable_states() {
    let mut s = VcssSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = s.add_constraint(mate());
    assert_eq!(s.handle(h.id).unwrap().status, ConStatus::Unsolved);
    assert_ne!(ConStatus::Met, ConStatus::Unsolved);
    assert_ne!(ConStatus::Conflict, ConStatus::Ignored);
}

/// U-SOL-3: freedom removals accumulate — removing translation after rotation
/// fixes the body completely.
#[test]
#[ignore = "U-SOL-3: DOF-mode encoding unverified"]
fn pin_dof_mode_removals_accumulate() {
    let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
    assert_eq!(b.dof_vars().len(), 3);
    b.remove_rotation_freedom();
    assert_eq!(b.dof_vars().len(), 2);
    b.remove_translation_freedom();
    assert_eq!(b.dof_vars().len(), 0);
    assert_eq!(b.state().n_dof, 0);
    b.restore_dof();
    assert_eq!(b.dof_vars().len(), 3);
}

/// U-SOL-3: the transcript journals API call names in order while activated.
#[test]
#[ignore = "U-SOL-3: transcript format unverified"]
fn pin_transcript_records_call_names() {
    let mut s = two_body_solver(10.0);
    let sys = s.system_mut();
    sys.activate_transcripting(true);
    sys.solve().unwrap();
    sys.explode(0.5);
    assert_eq!(sys.transcript(), &["solve", "explode"]);
}

/// U-SOL-3: the error codes reported through `errorCode` map to 0–4.
#[test]
#[ignore = "U-SOL-3: error code set unverified"]
fn pin_error_code_mapping() {
    assert_eq!(SolveErrorCode::Ok.as_i32(), 0);
    assert_eq!(SolveErrorCode::NonConvergent.as_i32(), 1);
    assert_eq!(SolveErrorCode::SingularSystem.as_i32(), 2);
    assert_eq!(SolveErrorCode::NullSystem.as_i32(), 3);
    assert_eq!(SolveErrorCode::InvalidHandle.as_i32(), 4);
}

/// U-SOL-4: the min-movement slot returns true without checking solve status,
/// restores the pre-solve poses on failure, and the equal-constraint variant
/// delegates with restore on.
#[test]
#[ignore = "U-SOL-4: assembly min-movement rule unverified"]
fn pin_min_movement_replay_shape() {
    let mut s = two_body_solver(-5.0); // unsatisfiable
    assert!(s.system_mut().min_movement_solve(0.0002, true));
    let b0 = s.system().body(0).unwrap();
    let b1 = s.system().body(1).unwrap();
    assert_eq!((b0.x, b0.y), (0.0, 0.0));
    assert_eq!((b1.x, b1.y), (3.0, 4.0));
    assert!(s.system_mut().min_movement_solve_for_equal_cons(0.0002));
}

/// U-SOL-5: no solve path in this crate produces the offset phase triple
/// (1,0,1); the constant exists for parity with the observed status shape.
#[test]
#[ignore = "U-SOL-5: offset phase unmodelled"]
fn pin_offset_phase_never_produced() {
    let mut s = two_body_solver(10.0);
    assert!(s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_eq!(s.phase().offset, 0);
    assert_eq!(
        SolvePhase::OFFSET,
        SolvePhase {
            started: 1,
            entered: 0,
            offset: 1
        }
    );
}

/// U-SOL-8: the version string round-trips whatever the host set (empty by
/// default).
#[test]
#[ignore = "U-SOL-8: version string roles unconfirmed"]
fn pin_version_string_roundtrip() {
    let mut s = VcssSystem::new();
    assert_eq!(s.version_number(), "");
    s.set_version_number("6.1.4.0");
    assert_eq!(s.version_number(), "6.1.4.0");
}

/// U-TOL-1: the modelled tolerance defaults are the kernel-typical 1e-7 pair.
#[test]
#[ignore = "U-TOL-1: tolerance defaults unverified"]
fn pin_default_tolerances() {
    let t = VcsMathTol::default();
    assert_eq!(t.lin_tol(), 1e-7);
    assert_eq!(t.ang_tol(), 1e-7);
}

/// U-CRT-1: the modelled creator inventory — row counts and the body lists
/// covering the per-variant body fields.
#[test]
#[ignore = "U-CRT-1: creator inventory unverified"]
fn pin_modelled_creator_inventory() {
    assert_eq!(mate().rows(), 2);
    assert_eq!(symmetry().rows(), 2);
    assert_eq!(dist(5.0).rows(), 1);
    assert_eq!(angle().rows(), 1);
    let dpl = Constraint2D::DistPtLn {
        geom: GeomPair {
            geom1: Some(0),
            geom2: None,
        },
        point: Local::pt(0.0, 0.0),
        point_body: 3,
        line1: Local::pt(0.0, 0.0),
        line1_body: 4,
        line2: Local::pt(1.0, 0.0),
        line2_body: 5,
        value: 1.0,
    };
    assert_eq!(dpl.bodies(), vec![3, 4, 5]);
}

/// U-CRT-1: radii are static — the residual reads the radius table directly
/// (no variable-radius handles).
#[test]
#[ignore = "U-CRT-1: variable-radius handles unverified"]
fn pin_radii_are_static() {
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    let rs = vec![1.0, 2.0];
    let c = Constraint2D::EqualRadii {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
    };
    let mut out = Vec::new();
    c.residuals(0, pose_fn(&bs, &rs), &mut out);
    assert!((out[0] - (1.0 - 2.0)).abs() < 1e-12);
}

/// U-CRT-1: the 3D operations are identity operations returning true until the
/// 3D creators land.
#[test]
#[ignore = "U-CRT-1: 3D operations unverified"]
fn pin_3d_operations_are_identity() {
    let mut s = two_body_solver(10.0);
    let poses = |s: &SketchConstraintSolver| {
        (0..2)
            .map(|i| {
                let b = s.system().body(i).unwrap();
                (b.x, b.y, b.angle)
            })
            .collect::<Vec<(f64, f64, f64)>>()
    };
    let before = poses(&s);
    assert!(s.system_mut().flattern());
    assert!(s.system_mut().globalize_bodies());
    assert!(s.system_mut().localize_bodies());
    assert_eq!(before, poses(&s));
}
