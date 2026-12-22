//! Ignored pin tests for the conventions registered in `UNCERTAIN.md`.
//!
//! Each pin encodes the modelled observable behaviour of one Fusion-unknown
//! convention. They are `#[ignore]`d until the convention is verified against the
//! live solver; run them with `cargo test -p cw-solver -- --ignored`.

use cw_solver::constraints::{Constraint2D, GeomPair, Local, pose_fn};
use cw_solver::rigid::RigidBody;
use cw_solver::tol::VcsMathTol;
use cw_solver::{
    ConStatus, JournalArg, SketchConstraintSolver, SolveErrorCode, SolvePhase, VcssError,
    VcssSystem,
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

/// Same-direction angle constraint with an explicit target value (P-F12: the
/// residual is `atan2(0, 1) - value`, so the residual magnitude is exactly
/// the value for parallel directions).
fn angle_value(value: f64) -> Constraint2D {
    Constraint2D::AngleVecVec {
        geom: GeomPair {
            geom1: Some(0),
            geom2: Some(1),
        },
        dir1: Local::pt(1.0, 0.0),
        dir2: Local::pt(1.0, 0.0),
        value,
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

/// U-SOL-1 (resolved): a failed single-constraint solve passes the verified
/// abort boundary — phase re-set (1,0,0), transaction aborted with false,
/// sketch graph cleared (both failure branches) — and then the
/// epilogue; the final observable phase is CLEAN. Pose rollback lives at the
/// sketch-document layer (the document transaction manager's abort); the model keeps the bodies
/// at the VCS layer (no pose rollback) and resets the derived constraint
/// statuses.
#[test]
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
/// constraint pointers plus a status object in the reference). Verified
/// transitions: `(1,0,0)` → `(1,1,0)` → `(0,0,0)`, no abort site;
/// failure is reported via the status object's error-add method with the
/// VCS solving-failed error code (native symbols and source lines: registry
/// §11). Modelled: a valid
/// set produces the same outcome as the empty set — the VCS-level subset effect
/// is unverified, the reference's set walk has an internal purpose the crate
/// does not model (registry §11) — and an unknown handle fails the entry closed before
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
/// the iteration cap. Checked 2026-12-21: the cap of 100 is not attributable to
/// the constraint Newton loop (loop classifications: registry §11) — so it stays
/// a crate convention.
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

/// U-SOL-2: both status-analysis variants share ONE rank-wise computation —
/// each movable body's status is the projection of the Jacobian null space
/// onto that body's DOF columns, the full active Jacobian and its null space
/// rebuilt per body (the exclusion set drops handles before the Jacobian is
/// formed). Checked 2026-12-21: no
/// new evidence this wave for the native `bodyConstrainedStatusAnalysis`
/// rank-wise reading — native parity stays open, so the pin stays ignored.
#[test]
#[ignore = "U-SOL-2: rank-wise status analysis parity unverified"]
fn pin_light_status_analysis_is_projected_motion() {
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

    // Redundant-row discriminator (F5): two identical mates produce four rows,
    // but the duplicate adds no rank — the body keeps its rotation, so the
    // projected-motion analysis reports unconstrained. A row-counting proxy
    // comparing 4 rows against 3 DOF would report constrained.
    let mut dup = VcssSystem::new();
    let mut dup_anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
    dup_anchored.set_grounded(true);
    dup.add_body(dup_anchored);
    dup.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    dup.add_constraint(mate()).unwrap();
    dup.add_constraint(mate()).unwrap();
    let dup_statuses = dup.body_constrained_status_analysis(false).unwrap();
    assert!(!dup_statuses[1].constrained); // 4 rows, rank 2 -> motion 1
    assert_eq!(dup_statuses[1].independent_constraints, 2);
}

/// U-SOL-3: the constraint status enum carries the four observable states; a
/// fresh constraint is Unsolved, and a successful solve marks every satisfied
/// constraint Met. Checked 2026-12-21 (revised on review): the native status
/// formatter is a dispatch over the same status enum that the
/// constraint-handle status getter returns and that
/// the transcript-manager status logger accepts — one shared enum, not two
/// candidates (the dispatch mechanism, the exact case count and labels:
/// registry §11) — so the
/// crate's four states are a projection of the native enum; the full enum
/// stays unverified against crate behaviour.
#[test]
#[ignore = "U-SOL-3: complete status enum unverified"]
fn pin_status_enum_observable_states() {
    // Tripwire (P-F12: the pin used to check the enum with pairwise
    // inequalities, which establish no behavior for any state): the exhaustive
    // match accounts for every modelled status state and forces an update here
    // when the enum grows.
    let label = |st: ConStatus| match st {
        ConStatus::Met => "met",
        ConStatus::Unsolved => "unsolved",
        ConStatus::Conflict => "conflict",
        ConStatus::Ignored => "ignored",
    };
    assert_eq!(label(ConStatus::Met), "met");
    assert_eq!(label(ConStatus::Unsolved), "unsolved");
    assert_eq!(label(ConStatus::Conflict), "conflict");
    assert_eq!(label(ConStatus::Ignored), "ignored");

    // Observed transition 1: a fresh handle is Unsolved.
    let mut s = VcssSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = s.add_constraint(mate()).unwrap();
    assert_eq!(s.handle(h.id).unwrap().status, ConStatus::Unsolved);

    // Observed transition 2: a failed solve records the unsatisfied constraint
    // Conflict at the system level (an unsatisfiable distance on a fixed
    // system; the bridge's verified abort boundary resets it afterwards).
    let mut bad = VcssSystem::new();
    let mut g0 = RigidBody::new(0, 0.0, 0.0, 0.0);
    g0.set_grounded(true);
    bad.add_body(g0);
    let mut g1 = RigidBody::new(1, 3.0, 4.0, 0.0);
    g1.set_grounded(true);
    bad.add_body(g1);
    let hb = bad.add_constraint(dist(-5.0)).unwrap();
    assert!(bad.solve().is_err());
    assert_eq!(bad.handle(hb.id).unwrap().status, ConStatus::Conflict);

    // Observed transition 3: a successful solve flips the satisfied handle to
    // Met. Ignored is modelled but no modelled call path produces it.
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
/// fixes the body completely. Checked 2026-12-21: the four DOF entry points
/// are verified as separate replay calls, consistent with separate per-DOF-kind
/// operations; the exact
/// DOF-mode encoding behind `setDOFMode` is not captured.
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

/// U-SOL-3 (resolved): the transcript journals structured calls — the verified
/// call name plus the arguments/mutations the replay reads (handles, counts).
/// The record shape is confirmed by the VCS replay bodies, which read the
/// transcript's named arguments (DOF replays; min-movement replays). The wire
/// format of
/// the typed records stays unverified (P-F8); the pin checks the record shape.
#[test]
fn pin_transcript_records_structured_calls() {
    let (mut s, _h) = two_body_solver_with_handle(10.0);
    let sys = s.system_mut();
    sys.activate_transcripting(true);
    sys.solve().unwrap();
    sys.explode(0.5);
    let t = sys.transcript();
    assert_eq!(t.len(), 2);
    // F4: the record shape is checked on the typed fields, not the rendered
    // projection — exact call names plus the complete argument list. solve
    // takes no arguments; explode carries its factor as a Number argument.
    assert_eq!(t[0].call, "solve");
    assert!(t[0].args.is_empty(), "{:?}", t[0].args);
    assert_eq!(t[1].call, "explode");
    assert_eq!(t[1].args, vec![JournalArg::Number(0.5)]);
}

/// U-SOL-3: the error codes reported through `errorCode` map to 0–4. Checked
/// 2026-12-21: the native error-code container's location and component
/// (registry §11); the 0–4 strings are crate-assigned and not verified
/// against the native container.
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
/// delegates with restore on. Checked 2026-12-21 (refined on review): the
/// replay shapes are verified — the first replay reads its six inputs and
/// invokes the min-movement slot (the slot call's reserved argument: value
/// and ABI position — registry §11); the equal-cons replay forwards the transcript's recorded
/// restore value to its slot (it does not
/// force restore on internally; init/overwrite order and native slot offsets:
/// registry §11);
/// the internal semantics of the slot calls stay unverified.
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

/// U-SOL-5 (resolved, refined on review): the offset triple (1,0,1) is
/// written on DISTINCT paths — `solveWithMultiCons` has direct writes at
/// multiple sites (write-site count and source lines, the full branch
/// predicates and their collection-state tie, and the second write's
/// placement relative to the internal scan: registry §11),
/// and `solveWithOffsets` enters offset processing through either entry
/// family (the entry predicates, source lines and the binding/write
/// ordering: registry §11).
/// This crate models no offsets, so every modelled solve path ends at CLEAN,
/// success or failure, and records its local transition sequence separately;
/// the regression below keeps that crate-level claim honest.
#[test]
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

/// U-SOL-8 (resolved): the version number defaults to the crate's own package
/// version (`env!("CARGO_PKG_VERSION")`); the native build-string literal is
/// in registry §11. Further binary version-string evidence: registry §11 — so
/// the override value is just an arbitrary crate-owned string. The host-settable round
/// trip stays a crate convention: the export table carries no version setter.
#[test]
fn pin_version_string_roundtrip() {
    let s = VcssSystem::new();
    assert_eq!(s.version_number(), env!("CARGO_PKG_VERSION"));
    let mut s2 = VcssSystem::new();
    s2.set_version_number("crate-owned-fixture");
    assert_eq!(s2.version_number(), "crate-owned-fixture");
}

/// U-TOL-1 (resolved): the modelled tolerance defaults are the library's verified
/// tolerance-template initials — linear `1e-5`, angular `1e-4` (template
/// storage and provenance: registry §11; see `UNCERTAIN.md`).
/// P-F12: the pin drives the defaults THROUGH the residual decisions — the
/// boundary at the default tolerance (inclusive `abs() <= tol`) and the
/// per-row-kind selection (angular rows against `angTol`, the rest against
/// `linTol`) — not just the stored values.
#[test]
fn pin_default_tolerances() {
    let t = VcsMathTol::default();
    assert_eq!(t.lin_tol(), 1e-5);
    assert_eq!(t.ang_tol(), 1e-4);

    // The linear boundary at the default tolerance: a residual of exactly the
    // tolerance is satisfied (the verdict is inclusive); one ulp above is not.
    let tol = 1e-5f64;
    let mut at = VcssSystem::new();
    at.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    at.add_body(RigidBody::new(1, tol, 0.0, 0.0));
    at.add_constraint(dist(0.0)).unwrap();
    assert!(at.is_constraint_met());
    let mut over = VcssSystem::new();
    over.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    over.add_body(RigidBody::new(
        1,
        f64::from_bits(tol.to_bits() + 1),
        0.0,
        0.0,
    ));
    over.add_constraint(dist(0.0)).unwrap();
    assert!(!over.is_constraint_met());

    // The row-kind selection: a 5e-8 residual is satisfied as a linear row and
    // unsatisfied as an angular row under the split tolerances (lin=1e-3,
    // ang=1e-9), and satisfied as both rows under the default pair.
    let mut split_lin = VcssSystem::new();
    split_lin.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    split_lin.add_body(RigidBody::new(1, 5e-8, 0.0, 0.0));
    split_lin.set_tol(1e-3, 1e-9);
    split_lin.add_constraint(dist(0.0)).unwrap();
    assert!(split_lin.is_constraint_met());
    let mut split_ang = VcssSystem::new();
    split_ang.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    split_ang.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
    split_ang.set_tol(1e-3, 1e-9);
    split_ang.add_constraint(angle_value(5e-8)).unwrap();
    assert!(!split_ang.is_constraint_met());
    let mut def_lin = VcssSystem::new();
    def_lin.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    def_lin.add_body(RigidBody::new(1, 5e-8, 0.0, 0.0));
    def_lin.add_constraint(dist(0.0)).unwrap();
    assert!(def_lin.is_constraint_met());
    let mut def_ang = VcssSystem::new();
    def_ang.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    def_ang.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
    def_ang.add_constraint(angle_value(5e-8)).unwrap();
    assert!(def_ang.is_constraint_met());
}

/// U-CRT-1 (resolved): the modelled creator inventory — every variant's row
/// count and the body lists covering the per-variant body fields (P-F11: the
/// pin used to exercise five of the ten modelled variants). Checked
/// 2026-12-21: with the `tests/uncertain_gaps.rs` checks, the active
/// inventory checks the export counts as a consistency check against the
/// recorded values (the seven implemented rows added to the stored gap count
/// of 79 must total 86), the implemented/palette-side partition of the
/// modelled inventory (six implemented families + four palette-side
/// variants) and 16 selected representative spellings (one per gap family,
/// a few for the tangency subfamilies) — a change to an unrepresented export
/// can leave the check green; the exact 86-entry classification: registry §11.
#[test]
fn pin_modelled_creator_inventory() {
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
    let dpl_bodies = dpl.bodies();
    let geom = || GeomPair {
        geom1: Some(0),
        geom2: Some(1),
    };
    // Row counts over the whole modelled inventory: two rows for the two-row
    // families, one elsewhere.
    let inventory: Vec<(Constraint2D, usize)> = vec![
        (mate(), 2),
        (symmetry(), 2),
        (dist(5.0), 1),
        (angle(), 1),
        (Constraint2D::EqualRadii { geom: geom() }, 1),
        (
            Constraint2D::Perpendicular {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(0.0, 1.0),
            },
            1,
        ),
        (
            Constraint2D::Parallel {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(2.0, 0.0),
            },
            1,
        ),
        (
            Constraint2D::TangencyCirCir {
                geom: geom(),
                internal: false,
            },
            1,
        ),
        (
            Constraint2D::PointOnLine {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
            },
            1,
        ),
        (dpl, 1),
    ];
    assert_eq!(inventory.len(), 10, "modelled inventory size changed");
    for (c, rows) in &inventory {
        assert_eq!(c.rows(), *rows, "{} row count", c.kind_name());
    }
    // The body fields ride on the geom pair: SymmetryPtPtLn's line bodies are
    // part of its body list (the deletion/renumbering contract).
    let sym_bodies = symmetry().bodies();
    for b in [0, 1, 2] {
        assert!(
            sym_bodies.contains(&b),
            "body {b} missing from {sym_bodies:?}"
        );
    }
    assert_eq!(dpl_bodies, vec![3, 4, 5]);
}

/// U-CRT-1: radii are static — the residual reads the radius table directly
/// (no variable-radius handles). Checked 2026-12-21: the export table confirms
/// the variable-radius creators (circle, ellipse and B-spline-curve variants)
/// and the variable-radius geometry handle type (creator and handle
/// spellings: registry §11) — the crate's static radii are a registered
/// simplification, not a verified reference convention.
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
/// 3D creators land. Checked 2026-12-21: the `create3d*` set and the
/// BRep/external-geometry handles (native type family: registry §11) remain
/// unmodelled; the identity operations are crate placeholders.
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
