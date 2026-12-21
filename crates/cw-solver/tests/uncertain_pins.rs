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
    two_body_solver_with_handle(value).0
}

/// As [`two_body_solver`], also returning the distance handle.
fn two_body_solver_with_handle(value: f64) -> (SketchConstraintSolver, cw_solver::ConHandle) {
    let mut s = SketchConstraintSolver::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = sys.add_constraint(dist(value)).unwrap();
    (s, h)
}

/// U-SOL-1: a failed single-constraint solve passes the verified abort boundary
/// (phase re-set (1,0,0), transaction aborted, sketch graph cleared) and then the
/// epilogue; the final observable phase is CLEAN. The model keeps the system
/// intact (no pose rollback) and resets the derived constraint statuses.
#[test]
#[ignore = "U-SOL-1: abort rollback semantics unverified"]
fn pin_abort_resets_phase_and_keeps_system() {
    let (mut s, h) = two_body_solver_with_handle(-5.0); // cannot be met
    assert!(!s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert!(s.solve_transitions().contains(&SolvePhase::ENTRY));
    assert_ne!(s.error_code(), 0);
    assert!(!s.error_message().is_empty());
    assert!(s.system().body(0).is_some());
    assert!(s.system().body(1).is_some());
    assert_eq!(s.system().failed_constraints().len(), 1);
    // The aborted solve leaves the constraint unsatisfied and its handle
    // status reflects the failure (the abort boundary resets statuses).
    assert!(!s.system().is_constraint_met());
    assert_eq!(s.system().handle(h.id).unwrap().status, ConStatus::Unsolved);
}

/// U-SOL-1: the multi-cons entry takes a verified constraint set (a vector of
/// constraint pointers plus a status object in the reference). Modelled: a valid
/// set produces the same outcome as the empty set — the VCS-level subset effect
/// is unverified, the reference's iteration of the set is offset discovery, which
/// the crate does not model — and an unknown handle fails the entry closed before
/// the solve (the crate's handle-validation convention).
#[test]
#[ignore = "U-SOL-1: multi-cons set effect unverified"]
fn pin_multi_cons_set_effect_unverified() {
    let (mut whole, _) = two_body_solver_with_handle(10.0);
    assert!(whole.solve_with_multi_cons(&[]));
    let whole_pose = whole.system().body(1).map(|b| (b.x, b.y));

    let (mut subset, h) = two_body_solver_with_handle(10.0);
    assert!(subset.solve_with_multi_cons(&[h.id]));
    assert_eq!(
        whole_pose,
        subset.system().body(1).map(|b| (b.x, b.y)),
        "modelled: a valid constraint set does not change the outcome"
    );

    let (mut bad, _) = two_body_solver_with_handle(10.0);
    assert!(!bad.solve_with_multi_cons(&[99]));
    assert_ne!(bad.error_code(), 0);
    assert!(bad.error_message().contains("99"));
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

/// U-SOL-2: both status-analysis variants use the same count proxy when no
/// constraints are excluded; the light variant's exclusion set drops touching
/// constraints from the count.
#[test]
#[ignore = "U-SOL-2: light status analysis proxy unverified"]
fn pin_light_status_analysis_is_count_proxy() {
    let mut s = VcssSystem::new();
    let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
    anchored.set_grounded(true);
    s.add_body(anchored);
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h_mate = s.add_constraint(mate()).unwrap();
    s.add_constraint(angle()).unwrap();
    s.add_constraint(dist(5.0)).unwrap();
    let full = s.body_constrained_status_analysis(false).unwrap();
    let light = s.body_constrained_status_analysis(true).unwrap();
    assert_eq!(full, light);
    assert!(full.iter().all(|st| st.constrained));
    // Excluding the mate leaves angle + distance: two independent rows remove two
    // of the three DOF (rotation about the grounded body's origin survives), so the
    // body is not constrained.
    let excluded = s
        .body_constrained_status_analysis_with_exclusions(&[h_mate.id])
        .unwrap();
    assert!(!excluded[1].constrained);

    // Under-constrained: the distance alone leaves the free body unconstrained.
    let mut under = VcssSystem::new();
    under.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    under.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    under.add_constraint(dist(5.0)).unwrap();
    let statuses = under.body_constrained_status_analysis(false).unwrap();
    assert!(!statuses[1].constrained); // 1 row < 3 DOF
}

/// U-SOL-3: the constraint status enum carries the four observable states; a
/// fresh constraint is Unsolved, and a successful solve marks every satisfied
/// constraint Met.
#[test]
#[ignore = "U-SOL-3: complete status enum unverified"]
fn pin_status_enum_observable_states() {
    let mut s = VcssSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = s.add_constraint(mate()).unwrap();
    assert_eq!(s.handle(h.id).unwrap().status, ConStatus::Unsolved);
    assert_ne!(ConStatus::Met, ConStatus::Unsolved);
    assert_ne!(ConStatus::Conflict, ConStatus::Ignored);
    // Satisfying the system flips the touched handle to Met.
    let mut s2 = VcssSystem::new();
    let mut grounded = RigidBody::new(0, 0.0, 0.0, 0.0);
    grounded.set_grounded(true);
    s2.add_body(grounded);
    s2.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
    let h2 = s2.add_constraint(dist(1.0)).unwrap();
    s2.solve().unwrap();
    assert!(matches!(s2.handle(h2.id).unwrap().status, ConStatus::Met));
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

/// U-SOL-3: the transcript journals structured calls — the verified call name
/// plus the arguments/mutations the replay reads (handles, counts).
#[test]
#[ignore = "U-SOL-3: transcript format unverified"]
fn pin_transcript_records_structured_calls() {
    let (mut s, _h) = two_body_solver_with_handle(10.0);
    let sys = s.system_mut();
    sys.activate_transcripting(true);
    sys.solve().unwrap();
    sys.explode(0.5);
    let t = sys.transcript();
    // Call names are verified; the record shape (name + arguments) is the
    // crate convention for what VCS replay reads.
    assert!(t[0].starts_with("solve"), "{}", t[0]);
    assert!(
        t.iter()
            .any(|e| e.starts_with("explode") && e.contains('1')),
        "{t:?}"
    );
    assert_eq!(t.len(), 2);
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

/// U-SOL-5: the offset triple (1,0,1) is confirmed in both solve paths but only
/// under the legacy-offset gate, which this crate does not model; every modelled
/// solve path ends at CLEAN, success or failure, and records its local
/// transition sequence separately.
#[test]
#[ignore = "U-SOL-5: offset phase transition unverified"]
fn pin_offset_phase_never_produced_by_modelled_paths() {
    let mut s = two_body_solver(10.0);
    assert!(s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::CLEAN]
    );

    // Multi-constraint path: its own entry → entered → epilogue sequence.
    let mut m = two_body_solver(10.0);
    assert!(m.solve_with_multi_cons(&[]));
    assert_eq!(
        m.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(m.phase(), SolvePhase::CLEAN);

    // The offset constant keeps the verified shape (1,0,1); no modelled path produces it.
    assert_eq!(
        SolvePhase::OFFSET,
        SolvePhase {
            started: 1,
            entered: 0,
            offset: 1
        }
    );
    assert!(
        m.solve_transitions()
            .iter()
            .all(|p| *p != SolvePhase::OFFSET)
    );

    // A failed single-constraint solve passes the abort boundary (1,0,0) but the
    // epilogue still ends at CLEAN.
    let mut bad = two_body_solver(-5.0);
    assert!(!bad.solve());
    assert_eq!(bad.phase(), SolvePhase::CLEAN);
    assert_eq!(
        bad.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTRY, SolvePhase::CLEAN]
    );
}

/// U-SOL-8: the version number defaults to the build string observed in the
/// static getter (`187.0.0.65535`); the host can overwrite it and the value
/// round-trips (crate convention — the host-settable path is not verified).
#[test]
#[ignore = "U-SOL-8: version string roles unconfirmed"]
fn pin_version_string_roundtrip() {
    let s = VcssSystem::new();
    assert_eq!(s.version_number(), "187.0.0.65535");
    let mut s2 = VcssSystem::new();
    s2.set_version_number("6.1.4.0");
    assert_eq!(s2.version_number(), "6.1.4.0");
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
