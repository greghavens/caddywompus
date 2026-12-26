//! Behaviour tests for the solve protocol, the statuses, the freedom analysis, the
//! least-motion and assembly solves, the body freedoms, the journal, the radii and the
//! group frames.

use cw_solver::bridge::{DISTURBANCE_TOLERANCE, OVER_CONSTRAINED};
use cw_solver::constraints::{BodyPair, Constraint2D, DimVar, DistanceMode, Local};
use cw_solver::rigid::{DofMode, KEEP_STILL, RigidBody};
use cw_solver::system::solve_mode;
use cw_solver::tol::Tolerances;
use cw_solver::{
    AssemblyState, ConstraintStatus, ConstraintSystem, FailureClass, JournalArg, RecordKind,
    SketchSolveBridge, SolvePhase, SolverError,
};

fn pair(a: usize, b: usize) -> BodyPair {
    BodyPair {
        body_a: Some(a),
        body_b: Some(b),
    }
}

fn dist_between(a: usize, b: usize, value: f64) -> Constraint2D {
    Constraint2D::PointPointDistance {
        geom: pair(a, b),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        value,
        signed: false,
        dir: Local::pt(1.0, 0.0),
    }
}

fn dist(value: f64) -> Constraint2D {
    dist_between(0, 1, value)
}

fn coincident() -> Constraint2D {
    Constraint2D::CoincidentPoints {
        geom: pair(0, 1),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
    }
}

fn angle_value(value: f64) -> Constraint2D {
    Constraint2D::angle(
        pair(0, 1),
        Local::pt(1.0, 0.0),
        Local::pt(1.0, 0.0),
        0,
        value,
        0,
    )
}

fn angle() -> Constraint2D {
    angle_value(0.0)
}

/// Body 1's origin on the x-axis of body 0.
fn on_x_axis() -> Constraint2D {
    Constraint2D::PointOnLine {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
    }
}

fn grounded(id: usize, x: f64, y: f64) -> RigidBody {
    let mut b = RigidBody::new(id, x, y, 0.0);
    b.set_grounded(true);
    b
}

/// Body 0 grounded at the origin, body 1 free at (3, 4).
fn anchored_pair() -> ConstraintSystem {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s
}

fn pose(s: &ConstraintSystem, i: usize) -> (f64, f64, f64) {
    let b = s.body(i).unwrap();
    (b.x, b.y, b.angle)
}

fn close(a: (f64, f64, f64), b: (f64, f64, f64)) -> bool {
    (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9 && (a.2 - b.2).abs() < 1e-9
}

/// Two free bodies 5 apart plus one distance constraint.
fn two_body_solver(value: f64) -> SketchSolveBridge {
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.add_constraint(dist(value)).unwrap();
    s
}

/// Both bodies grounded 5 apart, held at a distance of 10.
fn unsolvable_solver() -> SketchSolveBridge {
    let mut s = two_body_solver(10.0);
    s.system_mut().set_grounded(0, true).unwrap();
    s.system_mut().set_grounded(1, true).unwrap();
    s
}

// ------------------------------------------------------------------ solve protocol

#[test]
fn a_failed_solve_restores_the_poses_and_marks_the_unmet_constraints() {
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(grounded(0, 0.0, 0.0));
    sys.add_body(grounded(1, 3.0, 4.0));
    sys.add_body(RigidBody::new(2, 2.0, 0.0, 0.0));
    let h = sys.add_constraint(dist(10.0)).unwrap();
    let free = sys.add_constraint(dist_between(0, 2, 2.0)).unwrap();
    let before: Vec<_> = (0..3).map(|i| pose(s.system(), i)).collect();
    assert!(!s.solve());
    assert_eq!(s.phase(), SolvePhase::CLEAN);
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(s.error_code(), 11);
    assert_eq!(s.error(), Some(FailureClass::SolvingFailed));
    assert!(!s.error_message().is_empty());
    let after: Vec<_> = (0..3).map(|i| pose(s.system(), i)).collect();
    assert_eq!(before, after);
    let sys = s.system();
    assert_eq!(
        sys.handle(h.id).unwrap().status,
        ConstraintStatus::Inconsistent
    );
    assert_eq!(sys.rejected_constraints(), &[h.id]);
    // The status is not reset by a later look at the system.
    assert_eq!(
        sys.handle(h.id).unwrap().status,
        ConstraintStatus::Inconsistent
    );
    // A constraint met at the restored pose is not listed.
    assert_eq!(
        sys.handle(free.id).unwrap().status,
        ConstraintStatus::Solved
    );
}

#[test]
fn a_sketch_solve_runs_at_the_sketch_tolerance_and_restores_the_defaults() {
    // A 5e-6 gap is met at the default 1e-5 linear tolerance but not at the sketch
    // solve tolerance of 1e-6: the sketch solve closes it.
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(grounded(0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 5e-6, 0.0, 0.0));
    sys.add_constraint(dist(0.0)).unwrap();
    sys.set_tolerances(1e-3, 1e-3);
    assert!(sys.all_constraints_met());
    assert!(s.solve());
    let x = s.system().body(1).unwrap().x;
    assert!(x.abs() < 1e-6, "{x}");
    assert_eq!(s.system().linear_tolerance(), 1e-5);
    assert_eq!(s.system().angular_tolerance(), 1e-4);
}

#[test]
fn the_offset_phase_is_never_produced_here() {
    let mut s = two_body_solver(10.0);
    assert!(s.solve());
    assert_eq!(
        s.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    let mut m = two_body_solver(10.0);
    assert!(m.solve_subset(&[]));
    assert_eq!(
        m.solve_transitions(),
        &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
    );
    assert_eq!(
        SolvePhase::OFFSET,
        SolvePhase {
            started: 1,
            entered: 0,
            offset: 1
        }
    );
    let mut bad = unsolvable_solver();
    assert!(!bad.solve());
    assert!(!bad.solve_subset(&[]));
    for t in [
        s.solve_transitions(),
        m.solve_transitions(),
        bad.solve_transitions(),
    ] {
        assert!(t.iter().all(|p| *p != SolvePhase::OFFSET));
    }
}

// ------------------------------------------------------------------ constraint-set solve

/// Body 0 grounded at the origin, body 1 free at (3, 4), h1 = 5 (met) and h2 = 6
/// between them; bodies 2 and 3 apart from them with an unmet distance h3.
fn set_fixture() -> (SketchSolveBridge, [usize; 3]) {
    let mut s = SketchSolveBridge::new();
    let sys = s.system_mut();
    sys.add_body(grounded(0, 0.0, 0.0));
    sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    sys.add_body(RigidBody::new(2, 10.0, 0.0, 0.0));
    sys.add_body(RigidBody::new(3, 11.0, 0.0, 0.0));
    let h1 = sys.add_constraint(dist(5.0)).unwrap().id;
    let h2 = sys.add_constraint(dist(6.0)).unwrap().id;
    let h3 = sys.add_constraint(dist_between(2, 3, 4.0)).unwrap().id;
    (s, [h1, h2, h3])
}

#[test]
fn a_constraint_set_solve_works_on_the_touched_clusters_only() {
    for set in [vec![0usize, 1], vec![0]] {
        let (mut s, [h1, h2, h3]) = set_fixture();
        s.system_mut()
            .set_status(h1, ConstraintStatus::Solved)
            .unwrap();
        let before: Vec<_> = (0..4).map(|i| pose(s.system(), i)).collect();
        assert!(!s.solve_subset(&set));
        assert_eq!(
            s.solve_transitions(),
            &[SolvePhase::ENTRY, SolvePhase::ENTERED, SolvePhase::CLEAN]
        );
        assert_eq!(s.error_code(), 11);
        assert_eq!(s.error(), Some(FailureClass::SolvingFailed));
        let after: Vec<_> = (0..4).map(|i| pose(s.system(), i)).collect();
        assert_eq!(before, after);
        let sys = s.system();
        assert_eq!(sys.rejected_constraints(), &[h2]);
        assert_eq!(sys.handle(h1).unwrap().status, ConstraintStatus::Solved);
        assert_eq!(
            sys.handle(h2).unwrap().status,
            ConstraintStatus::Inconsistent
        );
        // The untouched cluster is left alone.
        assert_eq!(sys.handle(h3).unwrap().status, ConstraintStatus::NotSolved);
        assert!(sys.body(0).unwrap().grounded && !sys.body(1).unwrap().grounded);
    }
}

#[test]
fn a_constraint_set_solve_puts_compatible_constraints_back_in_creation_order() {
    let build = || {
        let mut s = SketchSolveBridge::new();
        let sys = s.system_mut();
        sys.add_body(grounded(0, 0.0, 0.0));
        sys.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        let a = sys.add_constraint(dist(8.0)).unwrap().id;
        let b = sys.add_constraint(on_x_axis()).unwrap().id;
        (s, a, b)
    };
    let (mut fwd, a, b) = build();
    assert!(fwd.solve_subset(&[a, b]));
    let (mut rev, a2, b2) = build();
    assert!(rev.solve_subset(&[b2, a2]));
    assert_eq!(pose(fwd.system(), 1), pose(rev.system(), 1));
    assert!(fwd.all_constraints_met());
    assert_eq!(
        fwd.system().handle(a).unwrap().status,
        ConstraintStatus::Solved
    );
    // Solving the untouched cluster leaves the first one as it is.
    let (mut s, [_, h2, h3]) = set_fixture();
    s.system_mut().set_value(h2, 5.0).unwrap();
    assert!(s.solve_subset(&[h3]));
    assert_eq!(pose(s.system(), 1), (3.0, 4.0, 0.0));
    assert_eq!(
        s.system().handle(h2).unwrap().status,
        ConstraintStatus::NotSolved
    );
    let (x2, _, _) = pose(s.system(), 2);
    let (x3, _, _) = pose(s.system(), 3);
    assert!(((x3 - x2).abs() - 4.0).abs() < 1e-5);
}

// ------------------------------------------------------------------ convergence

#[test]
fn a_solve_reports_its_steps_attempts_and_residual() {
    let mut s = two_body_solver(10.0);
    let report = s.system_mut().solve().unwrap();
    assert!(report.converged);
    assert_eq!(report.attempts, 1);
    assert!((1..=cw_solver::system::STEP_LIMIT).contains(&report.iterations));
    assert!(report.final_residual <= cw_solver::system::ATTEMPT_THRESHOLDS[0]);

    let mut bad = unsolvable_solver();
    match bad.system_mut().solve() {
        Err(SolverError::Inconsistent { iterations }) => {
            assert!(iterations <= 2 * cw_solver::system::STEP_LIMIT);
        }
        other => panic!("expected Inconsistent, got {other:?}"),
    }
}

// ------------------------------------------------------------------ statuses

#[test]
fn the_status_enumeration_has_23_values() {
    assert_eq!(ConstraintStatus::ALL.len(), 23);
    for (i, st) in ConstraintStatus::ALL.iter().enumerate() {
        assert_eq!(st.as_i32(), i as i32);
        assert_eq!(ConstraintStatus::from_i32(i as i32), Some(*st));
    }
    assert_eq!(ConstraintStatus::from_i32(23), None);
    assert_eq!(ConstraintStatus::from_i32(-1), None);
    assert_eq!(ConstraintStatus::Null.as_i32(), 0);
    assert_eq!(ConstraintStatus::Failed.as_i32(), 2);
    assert_eq!(ConstraintStatus::SolvedExternally.as_i32(), 5);
    assert_eq!(ConstraintStatus::Solved.as_i32(), 9);
    assert_eq!(ConstraintStatus::Inconsistent.as_i32(), 11);
    assert_eq!(ConstraintStatus::SolvedWithoutAnalysis.as_i32(), 12);
    assert_eq!(ConstraintStatus::Redundant.as_i32(), 14);
    assert_eq!(ConstraintStatus::NotSolved.as_i32(), 16);
    assert!(ConstraintStatus::Solved.is_success());
    assert!(ConstraintStatus::SolvedWithoutAnalysis.is_success());
    assert!(!ConstraintStatus::Redundant.is_success());
    assert_eq!(
        ConstraintStatus::describe(8),
        ConstraintStatus::describe(99)
    );
    assert_eq!(
        ConstraintStatus::describe(15),
        ConstraintStatus::describe(99)
    );
}

#[test]
fn analyzed_statuses_are_preserved_on_inactive_constraints() {
    let mut s = anchored_pair();
    s.set_solve_mode(solve_mode::WITH_ANALYSIS);
    let h = s.add_constraint(dist(10.0)).unwrap();
    assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::NotSolved);
    s.solve().unwrap();
    assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Solved);
    // An inactive constraint keeps its status through later solves.
    s.set_handle_active(h.id, false).unwrap();
    s.set_value(h.id, 3.0).unwrap();
    s.solve().unwrap();
    assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Solved);
    // A failed solve marks the unmet constraint Inconsistent.
    s.set_grounded(1, true).unwrap();
    s.set_handle_active(h.id, true).unwrap();
    assert!(s.solve().is_err());
    assert_eq!(
        s.handle(h.id).unwrap().status,
        ConstraintStatus::Inconsistent
    );
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Inconsistent);
    assert_eq!(s.check_constraint(99), ConstraintStatus::Failed);
}

// ------------------------------------------------------------------ error codes

#[test]
fn errors_map_to_solver_statuses_and_wrapper_codes() {
    assert_eq!(
        SolverError::Inconsistent { iterations: 3 }.status(),
        ConstraintStatus::Inconsistent
    );
    assert_eq!(SolverError::NullSystem.status(), ConstraintStatus::Null);
    for e in [
        SolverError::InvalidHandle,
        SolverError::Numerical,
        SolverError::DependencyUnsolved,
        SolverError::BodyNotPlaced,
    ] {
        assert_eq!(e.status(), ConstraintStatus::Failed);
    }
    let mut ok = two_body_solver(10.0);
    assert!(ok.solve());
    assert_eq!((ok.error_code(), ok.error_key()), (0, ""));
    let mut bad = unsolvable_solver();
    assert!(!bad.solve());
    assert_eq!((bad.error_code(), bad.error_key()), (11, "SolvingFailed"));
    let mut unknown = two_body_solver(10.0);
    assert!(!unknown.solve_subset(&[42]));
    assert_eq!(
        (unknown.error_code(), unknown.error_key()),
        (0, "SolvingFailed")
    );
    assert_eq!(OVER_CONSTRAINED, 14);
    assert_eq!(FailureClass::of_code(14).key(), "OverConstrained");
}

// ------------------------------------------------------------------ freedom analysis

#[test]
fn the_freedom_analysis_follows_the_known_side() {
    let dof = |s: &mut ConstraintSystem, quick: bool| {
        let r = s.body_freedom_report(quick).unwrap();
        (
            r.bodies[1].rotation_dof,
            r.bodies[1].translation_dof,
            r.bodies[1].constrained,
        )
    };
    // Coincidence alone: pinned, can still turn.
    let mut s = anchored_pair();
    s.add_constraint(coincident()).unwrap();
    assert_eq!(dof(&mut s, true), (1, 0, false));
    // Coincidence plus angle: constrained.
    s.add_constraint(angle()).unwrap();
    assert_eq!(dof(&mut s, true), (0, 0, true));
    assert_eq!(dof(&mut s, false), (0, 0, true));
    // Point on a line alone: slides along it.
    let mut l = anchored_pair();
    l.add_constraint(on_x_axis()).unwrap();
    assert_eq!(dof(&mut l, true), (1, 1, false));
    // Point on a line, angle and a distance: constrained.
    l.add_constraint(angle()).unwrap();
    l.add_constraint(dist(5.0)).unwrap();
    assert_eq!(dof(&mut l, true), (0, 0, true));
    // A distance alone: one freedom gone, two left.
    let mut d = anchored_pair();
    d.add_constraint(dist(5.0)).unwrap();
    assert_eq!(dof(&mut d, true), (1, 1, false));
    // Equal radii alone: nothing removed.
    let mut r = anchored_pair();
    r.add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    assert_eq!(dof(&mut r, true), (1, 2, false));
    // Angle alone with neither side known: nothing removed from either body.
    let mut free = ConstraintSystem::new();
    free.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    free.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    free.add_constraint(angle()).unwrap();
    let report = free.body_freedom_report(true).unwrap();
    for b in &report.bodies {
        assert_eq!(
            (b.rotation_dof, b.translation_dof, b.constrained),
            (1, 2, false)
        );
    }
}

#[test]
fn repeated_constraints_add_no_freedom_removal() {
    let mut dup = anchored_pair();
    dup.add_constraint(coincident()).unwrap();
    dup.add_constraint(coincident()).unwrap();
    let r = dup.body_freedom_report(false).unwrap();
    assert_eq!(
        (r.bodies[1].rotation_dof, r.bodies[1].translation_dof),
        (1, 0)
    );
    assert!(!r.bodies[1].constrained);
}

#[test]
fn the_full_analysis_probes_a_body_left_with_one_freedom() {
    // Body 1 is pinned at its origin to body 0 and a second point of body 1 sits on
    // body 0's x-axis: the bookkeeping leaves the rotation (the point on the line only
    // slides a pinned body by turning it), the probe finds it cannot turn.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
    s.add_constraint(coincident()).unwrap();
    s.add_constraint(Constraint2D::PointOnLine {
        geom: pair(1, 0),
        point: Local::pt(2.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
    })
    .unwrap();
    let quick = s.body_freedom_report(true).unwrap();
    let full = s.body_freedom_report(false).unwrap();
    assert_eq!(full.status, ConstraintStatus::Solved);
    assert!(full.bodies[1].constrained);
    assert!(quick.bodies[1].rotation_dof <= 1);
}

#[test]
fn exclusions_apply_for_the_analysis_only() {
    let mut s = anchored_pair();
    let h_coincident = s.add_constraint(coincident()).unwrap();
    s.add_constraint(angle()).unwrap();
    let excluded = s.body_freedom_report_excluding(&[h_coincident.id]).unwrap();
    assert_eq!(
        (
            excluded.bodies[1].rotation_dof,
            excluded.bodies[1].translation_dof
        ),
        (0, 2)
    );
    assert!(!excluded.bodies[1].constrained);
    assert!(s.handle(h_coincident.id).unwrap().active);
    // An excluded constraint that was inactive comes back active.
    s.set_handle_active(h_coincident.id, false).unwrap();
    s.body_freedom_report_excluding(&[h_coincident.id]).unwrap();
    assert!(s.handle(h_coincident.id).unwrap().active);
}

// ------------------------------------------------------------------ one-body and ordered solves

fn dependent_pair(dep_grounded: bool) -> ConstraintSystem {
    let mut s = ConstraintSystem::new();
    let mut d = RigidBody::new(0, 0.0, 0.0, 0.0);
    d.set_grounded(dep_grounded);
    s.add_body(d);
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_dependency(1, 0).unwrap();
    s.add_constraint(dist(10.0)).unwrap();
    s
}

#[test]
fn a_one_body_solve_needs_its_dependency_solved() {
    // Grounded dependency: the body is placed.
    let mut s = dependent_pair(true);
    let report = s.solve_body(1).unwrap();
    assert_eq!(report.status, ConstraintStatus::SolvedExternally);
    assert!(s.all_constraints_met());
    assert_eq!(pose(&s, 0), (0.0, 0.0, 0.0));
    // Free dependency never solved: the call fails and nothing moves.
    let mut f = dependent_pair(false);
    assert_eq!(f.solve_body(1), Err(SolverError::DependencyUnsolved));
    assert_eq!(pose(&f, 1), (3.0, 4.0, 0.0));
    // Once the dependency is placed by a one-body solve, the dependent can follow.
    f.solve_body(0).unwrap();
    f.solve_body(1).unwrap();
    // A dependency positioned by a full solve counts as solved too.
    let mut p = dependent_pair(false);
    p.solve().unwrap();
    p.set_value(0, 12.0).unwrap();
    p.solve_body(1).unwrap();
    assert!(p.all_constraints_met());
    // A dependency that asks to be kept still never counts as solved.
    let mut k = dependent_pair(false);
    k.solve().unwrap();
    k.set_move_preference(0, KEEP_STILL).unwrap();
    assert_eq!(k.solve_body(1), Err(SolverError::DependencyUnsolved));
}

#[test]
fn a_one_body_solve_that_cannot_place_its_body() {
    // Body 1 cannot be 10 from body 0 and 1 from body 2 (they are 4 apart).
    let build = || {
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        s.add_body(grounded(2, 4.0, 0.0));
        s.add_constraint(dist(10.0)).unwrap();
        s.add_constraint(dist_between(2, 1, 1.0)).unwrap();
        s
    };
    let mut s = build();
    assert!(matches!(
        s.solve_body(1),
        Err(SolverError::Inconsistent { .. })
    ));
    assert_eq!(pose(&s, 1), (3.0, 4.0, 0.0));
    let mut c = build();
    c.set_solve_mode(solve_mode::CONTINUE_PAST_INCONSISTENT);
    assert_eq!(c.solve_body(1), Err(SolverError::BodyNotPlaced));
    assert_eq!(pose(&c, 1), (3.0, 4.0, 0.0));
    // The body now counts as solved: a body depending on it can be solved.
    c.add_body(RigidBody::new(3, 9.0, 9.0, 0.0));
    c.add_dependency(3, 1).unwrap();
    c.add_constraint(dist_between(1, 3, 2.0)).unwrap();
    c.set_solve_mode(0);
    c.solve_body(3).unwrap();
}

#[test]
fn the_one_body_solve_applies_constraints_by_placement_priority() {
    let parallel = Constraint2D::angle(
        pair(0, 1),
        Local::dir(1.0, 0.0),
        Local::dir(1.0, 0.0),
        2,
        0.0,
        0,
    );
    let perpendicular = Constraint2D::angle(
        pair(0, 1),
        Local::dir(1.0, 0.0),
        Local::dir(0.0, 1.0),
        2,
        std::f64::consts::FRAC_PI_2,
        0,
    );
    assert_eq!(parallel.placement_priority(), 0);
    assert_eq!(angle_value(std::f64::consts::PI).placement_priority(), 0);
    assert_eq!(angle_value(0.5).placement_priority(), 2);
    assert_eq!(perpendicular.placement_priority(), 2);
    assert_eq!(coincident().placement_priority(), 3);
    assert_eq!(dist(5.0).placement_priority(), 3);
    assert_eq!(on_x_axis().placement_priority(), 6);
    assert_eq!(
        Constraint2D::EqualRadii { geom: pair(0, 1) }.placement_priority(),
        14
    );
    // A coincidence (3) and a point on a line (6) to different fixed bodies: the
    // coincidence places the body, the point on the line is then only checked.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.0, 3.0, 0.0));
    s.add_body(grounded(2, 0.0, 0.0));
    s.add_constraint(Constraint2D::PointOnLine {
        geom: pair(1, 2),
        point: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
    })
    .unwrap();
    s.add_constraint(coincident()).unwrap();
    s.solve_body(1).unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!(x.abs() < 1e-9 && y.abs() < 1e-9, "({x}, {y})");
}

// ------------------------------------------------------------------ least motion

#[test]
fn least_motion_moves_only_the_free_side() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_body(RigidBody::new(2, 20.0, 20.0, 0.0));
    let h = s.add_constraint(dist(10.0)).unwrap();
    let status = s.least_motion_solve(Some(h.id), DISTURBANCE_TOLERANCE, true);
    assert_eq!(status, ConstraintStatus::Solved);
    assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Solved);
    assert_eq!(pose(&s, 2), (20.0, 20.0, 0.0));
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 10.0).abs() < 1e-5);
}

#[test]
fn least_motion_reports_a_redundant_new_constraint() {
    // A second distance of 5 between the same two points: met, no rank verdict (the
    // grounded body ends its side), and both perturbed targets fail.
    let mut s = anchored_pair();
    let first = s.add_constraint(dist(5.0)).unwrap();
    assert!(
        s.least_motion_solve(Some(first.id), DISTURBANCE_TOLERANCE, true)
            .is_success()
    );
    let dup = s.add_constraint(dist(5.0)).unwrap();
    let out = s.least_motion_solve_with(
        Some(dup.id),
        &[],
        0,
        true,
        true,
        DISTURBANCE_TOLERANCE,
        true,
    );
    assert_eq!(out.status, ConstraintStatus::Redundant);
    assert_eq!(
        s.handle(dup.id).unwrap().status,
        ConstraintStatus::Redundant
    );
    assert_eq!(s.handle(first.id).unwrap().status, ConstraintStatus::Solved);
    // The equal-constraints variant: both new constraints implied by the others.
    let mut s = anchored_pair();
    let first = s.add_constraint(coincident()).unwrap();
    assert!(
        s.least_motion_solve(Some(first.id), DISTURBANCE_TOLERANCE, true)
            .is_success()
    );
    let a = s.add_constraint(coincident()).unwrap();
    let b = s.add_constraint(coincident()).unwrap();
    assert_eq!(
        s.least_motion_solve_equal([Some(a.id), Some(b.id)], DISTURBANCE_TOLERANCE),
        ConstraintStatus::Redundant
    );
    assert_eq!(s.handle(a.id).unwrap().status, ConstraintStatus::Redundant);
    assert_eq!(s.handle(b.id).unwrap().status, ConstraintStatus::Redundant);
}

#[test]
fn least_motion_takes_a_met_duplicate_without_a_value_as_solved() {
    // Equal radii twice between a grounded circle and a free one: the second is met, the
    // rank gives no verdict (the grounded body ends its side) and there is no target to
    // perturb, so it is taken as solved.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
    s.set_radius(0, 1.0).unwrap();
    s.set_radius(1, 2.0).unwrap();
    s.set_radius_variable(0, true).unwrap();
    s.set_radius_variable(1, true).unwrap();
    let first = s
        .add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    assert!(
        s.least_motion_solve(Some(first.id), DISTURBANCE_TOLERANCE, true)
            .is_success()
    );
    let dup = s
        .add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    assert_eq!(
        s.least_motion_solve(Some(dup.id), DISTURBANCE_TOLERANCE, true),
        ConstraintStatus::Solved
    );
}

#[test]
fn least_motion_failure_changes_nothing_with_restore_on_or_off() {
    for restore in [true, false] {
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0, 0.0));
        s.add_body(grounded(1, 3.0, 4.0));
        let h = s.add_constraint(dist(10.0)).unwrap();
        let status = s.least_motion_solve(Some(h.id), DISTURBANCE_TOLERANCE, restore);
        assert_eq!(status, ConstraintStatus::Inconsistent);
        assert_eq!(pose(&s, 1), (3.0, 4.0, 0.0));
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::NotSolved);
    }
}

#[test]
fn least_motion_leaves_excluded_bodies_alone() {
    let mut s = ConstraintSystem::new();
    s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    let h = s.add_constraint(dist(10.0)).unwrap();
    let out = s.least_motion_solve_with(
        Some(h.id),
        &[1],
        0,
        false,
        false,
        DISTURBANCE_TOLERANCE,
        true,
    );
    assert!(out.status.is_success(), "{out:?}");
    assert_eq!(out.disturbed, [None, None]);
    assert!(s.all_constraints_met());
}

// ------------------------------------------------------------------ assembly relaxation

fn line_distance(value: f64) -> Constraint2D {
    Constraint2D::PointLineDistance {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        point_body: 1,
        line1: Local::pt(0.0, 0.0),
        line1_body: 0,
        line2: Local::pt(1.0, 0.0),
        line2_body: 0,
        value,
    }
}

#[test]
fn the_assembly_solve_relaxes_the_lowest_priority_level() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
    let keep = s.add_constraint(dist(5.0)).unwrap();
    s.set_priority(keep.id, 2).unwrap();
    let drop = s.add_constraint(line_distance(7.0)).unwrap();
    s.set_priority(drop.id, 0).unwrap();
    let (status, state) = s.solve_assembly(true, false);
    assert!(status.is_success(), "{status:?}");
    assert_eq!(state, AssemblyState::Solved);
    assert!(s.handle(drop.id).is_none());
    assert!(s.handle(keep.id).is_some());
}

#[test]
fn the_assembly_solve_never_relaxes_priority_four_or_above() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
    let a = s.add_constraint(dist(5.0)).unwrap();
    s.set_priority(a.id, 4).unwrap();
    let b = s.add_constraint(line_distance(7.0)).unwrap();
    s.set_priority(b.id, 5).unwrap();
    let (status, state) = s.solve_assembly(true, false);
    assert_eq!(status, ConstraintStatus::Inconsistent);
    assert_eq!(state, AssemblyState::Inconsistent);
    assert!(s.handle(a.id).unwrap().active && s.handle(b.id).unwrap().active);
    // Without retry nothing is relaxed either.
    let (_, state) = s.solve_assembly(false, false);
    assert_eq!(state, AssemblyState::Inconsistent);
}

#[test]
fn the_targeted_pass_relaxes_other_value_constraints_of_the_failing_kind() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
    let met = s.add_constraint(dist(5.0)).unwrap();
    s.set_priority(met.id, 2).unwrap();
    let failing = s.add_constraint(dist(7.0)).unwrap();
    s.set_priority(failing.id, 0).unwrap();
    let (status, state) = s.solve_assembly(true, false);
    assert!(status.is_success());
    assert_eq!(state, AssemblyState::Solved);
    assert!(s.handle(met.id).is_none() || s.handle(failing.id).is_none());
    assert!(s.all_constraints_met());
}

// ------------------------------------------------------------------ body freedoms

#[test]
fn the_dof_mode_is_a_replaced_bitmask() {
    let mut s = anchored_pair();
    s.set_dof_mode(1, DofMode::DETERMINED_WHEN_TRANSLATION_FIXED)
        .unwrap();
    s.set_dof_mode(1, DofMode::DETERMINED_ONLY_WHEN_FIXED)
        .unwrap();
    assert_eq!(s.body(1).unwrap().dof_mode, DofMode(2));
    // Saved and put back.
    s.body_mut(1).unwrap().save_pose();
    s.set_dof_mode(1, DofMode::NOT_PAIR_PLACED).unwrap();
    assert!(s.restore_saved_dof(1).unwrap());
    assert_eq!(s.body(1).unwrap().dof_mode, DofMode(2));
    // A body counted as determined once its translation is fixed.
    s.set_dof_mode(1, DofMode::DETERMINED_WHEN_TRANSLATION_FIXED)
        .unwrap();
    s.add_constraint(coincident()).unwrap();
    assert!(s.body_freedom_report(true).unwrap().bodies[1].constrained);
    // A body that is not pair-placed never counts as determined.
    s.set_dof_mode(1, DofMode::NOT_PAIR_PLACED).unwrap();
    s.add_constraint(angle()).unwrap();
    assert!(!s.body_freedom_report(true).unwrap().bodies[1].constrained);
}

#[test]
fn rotation_and_translation_locks() {
    let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
    assert_eq!(b.dof_vars().len(), 3);
    b.lock_rotation();
    assert_eq!(b.dof_vars().len(), 2);
    assert_eq!(b.state().rotation_dof, 0);
    // A translation lock ties the body's origin to a reference body's.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 1.0, 2.0));
    s.add_body(RigidBody::new(1, 5.0, 5.0, 0.3));
    s.lock_translation(1, Some(0)).unwrap();
    s.lock_translation(1, Some(0)).unwrap(); // the same lock is not added twice
    assert_eq!(s.handles().filter(|h| h.hidden).count(), 1);
    s.lock_rotation(1, Some(0)).unwrap();
    s.solve().unwrap();
    let (x, y, a) = pose(&s, 1);
    assert!((x - 1.0).abs() < 1e-9 && (y - 2.0).abs() < 1e-9 && a.abs() < 1e-9);
    // Without a reference the translation lock does nothing; the rotation lock is the
    // body flag.
    s.lock_translation(1, None).unwrap();
    assert_eq!(s.handles().filter(|h| h.hidden).count(), 2);
    s.lock_rotation(1, None).unwrap();
    assert_eq!(s.body(1).unwrap().state().rotation_dof, 0);
}

// ------------------------------------------------------------------ journal

#[test]
fn the_journal_records_calls_long_operations_and_mutations() {
    let mut s = anchored_pair();
    s.set_journaling(true);
    let h = s.add_constraint(dist(10.0)).unwrap();
    s.set_value(h.id, 9.0).unwrap();
    s.solve().unwrap();
    s.explode(0.5);
    s.remove_constraint(h.id).unwrap();
    let t = s.transcript();
    let calls: Vec<(&str, RecordKind)> = t.iter().map(|r| (r.call, r.kind)).collect();
    assert_eq!(
        calls,
        vec![
            ("add_constraint", RecordKind::Call),
            ("set_value", RecordKind::Call),
            ("solve", RecordKind::Begin),
            ("solve", RecordKind::End),
            ("explode", RecordKind::Call),
            ("remove_constraint", RecordKind::Call),
        ]
    );
    assert_eq!(
        t[1].args,
        vec![JournalArg::Handle(h.id), JournalArg::Number(9.0)]
    );
    assert!(t[2].args.is_empty());
    assert_eq!(t[2].snapshot.len(), 2);
    assert_eq!(
        t[3].status,
        Some(ConstraintStatus::SolvedWithoutAnalysis.as_i32())
    );
    assert_eq!(t[4].args, vec![JournalArg::Number(0.5)]);
    assert!(t.iter().all(|r| r.line().starts_with(r.call)));
}

// ------------------------------------------------------------------ tolerances

#[test]
fn the_met_test_is_strict_at_the_default_tolerances() {
    let t = Tolerances::default();
    assert_eq!(t.linear_tolerance(), 1e-5);
    assert_eq!(t.angular_tolerance(), 1e-4);
    let gap = |x: f64| {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, x, 0.0, 0.0));
        s.add_constraint(dist(0.0)).unwrap();
        s.all_constraints_met()
    };
    // A residual of exactly the tolerance is unmet; one just below is met.
    assert!(!gap(1e-5));
    assert!(gap(f64::from_bits(1e-5f64.to_bits() - 1)));
    // Angular rows are checked against the angular tolerance.
    let turned = |value: f64, lin: f64, ang: f64| {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.set_tolerances(lin, ang);
        s.add_constraint(angle_value(value)).unwrap();
        s.all_constraints_met()
    };
    assert!(!turned(5e-8, 1e-3, 1e-9));
    assert!(turned(5e-8, 1e-5, 1e-4));
}

#[test]
fn the_solver_version_defaults_to_the_package_version() {
    let s = ConstraintSystem::new();
    assert_eq!(s.solver_version(), env!("CARGO_PKG_VERSION"));
    let mut s2 = ConstraintSystem::new();
    s2.set_solver_version("fixture");
    assert_eq!(s2.solver_version(), "fixture");
}

// ------------------------------------------------------------------ distances

#[test]
fn distance_targets_compare_by_magnitude_unless_signed() {
    // Unsigned point-line distance of -2 is met two units from the line.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 2.0, 0.0));
    let h = s.add_constraint(line_distance(-2.0)).unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // A signed point-point distance of -3 puts point 2 on the other side of point 1.
    let mut p = ConstraintSystem::new();
    p.add_body(grounded(0, 0.0, 0.0));
    p.add_body(RigidBody::new(1, 3.0, 0.0, 0.0));
    p.add_constraint(Constraint2D::PointPointDistance {
        geom: pair(0, 1),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        value: -3.0,
        signed: true,
        dir: Local::pt(1.0, 0.0),
    })
    .unwrap();
    p.solve().unwrap();
    let (x, y, _) = pose(&p, 1);
    assert!((x + 3.0).abs() < 1e-6 && y.abs() < 1e-6, "({x}, {y})");
}

// ------------------------------------------------------------------ radii

#[test]
fn equal_radii_rewire_variable_radii() {
    let circles = || {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        s.set_radius(0, 1.0).unwrap();
        s.set_radius(1, 2.0).unwrap();
        s
    };
    // A variable radius takes the fixed one's value and becomes fixed.
    let mut s = circles();
    s.set_radius_variable(0, true).unwrap();
    s.add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    s.solve().unwrap();
    assert_eq!((s.radius(0), s.radius(1)), (Some(2.0), Some(2.0)));
    assert!(!s.is_radius_variable(0));
    // Two variable radii share one value from then on (the first takes the second's).
    let mut v = circles();
    v.set_radius_variable(0, true).unwrap();
    v.set_radius_variable(1, true).unwrap();
    v.add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    v.solve().unwrap();
    assert_eq!((v.radius(0), v.radius(1)), (Some(2.0), Some(2.0)));
    v.set_radius(1, 3.0).unwrap();
    assert_eq!(v.radius(0), Some(3.0));
    // Two fixed radii: a pure check, the solve fails when they differ.
    let mut f = circles();
    f.add_constraint(Constraint2D::EqualRadii { geom: pair(0, 1) })
        .unwrap();
    assert!(matches!(f.solve(), Err(SolverError::Inconsistent { .. })));
    assert_eq!((f.radius(0), f.radius(1)), (Some(1.0), Some(2.0)));
}

// ------------------------------------------------------------------ group frames

#[test]
fn group_frames_compose_through_nested_groups() {
    let half_turn = std::f64::consts::FRAC_PI_2;
    let build = || {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 7.0, 7.0, 0.0));
        let outer = s
            .add_framed_group(Vec::new(), (1.0, 2.0, half_turn), None)
            .unwrap();
        s.add_framed_group(vec![0], (1.0, 0.0, 0.0), Some(outer))
            .unwrap();
        s
    };
    // Without framed groups the frame operations change nothing.
    let mut plain = ConstraintSystem::new();
    plain.add_body(RigidBody::new(0, 2.0, 3.0, 0.5));
    plain.to_global_frames(false);
    plain.to_local_frames();
    assert_eq!(pose(&plain, 0), (2.0, 3.0, 0.5));

    let mut s = build();
    s.to_global_frames(false);
    assert!(
        close(pose(&s, 0), (1.0, 3.0, half_turn)),
        "{:?}",
        pose(&s, 0)
    );
    assert_eq!(pose(&s, 1), (7.0, 7.0, 0.0));
    s.to_local_frames();
    assert!(close(pose(&s, 0), (0.0, 0.0, 0.0)), "{:?}", pose(&s, 0));

    // Flatten pushes the frames into the members and dissolves the groups.
    let mut f = build();
    f.flatten();
    assert!(
        close(pose(&f, 0), (1.0, 3.0, half_turn)),
        "{:?}",
        pose(&f, 0)
    );
    assert!(f.group(0).is_none() && f.group(1).is_none());
    // A group marked not flattenable is kept with its members.
    let mut k = build();
    k.set_group_flattenable(1, false).unwrap();
    k.flatten();
    assert!(k.group(1).is_some());
    assert_eq!(k.group_bodies(1), Some(&[0usize][..]));
}

#[test]
fn a_line_line_distance_solves_to_parallel_lines_at_the_distance() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.5, 2.0, 0.2));
    let h = s
        .add_constraint(Constraint2D::LineLineDistance {
            geom: pair(0, 1),
            a1: Local::pt(0.0, 0.0),
            a2: Local::pt(1.0, 0.0),
            b1: Local::pt(0.0, 0.0),
            b2: Local::pt(1.0, 0.0),
            value: 3.0,
        })
        .unwrap();
    s.solve().unwrap();
    let (_, y, angle) = pose(&s, 1);
    assert!(angle.sin().abs() < 1e-6, "angle {angle}");
    assert!((y.abs() - 3.0).abs() < 1e-6, "y {y}");
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
}

#[test]
fn a_signed_point_line_distance_puts_a_positive_value_on_the_left() {
    for (value, y) in [(2.0, 2.0), (-2.0, -2.0)] {
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.5, 0.0));
        s.add_constraint(Constraint2D::SignedPointLineDistance {
            geom: pair(1, 0),
            point: Local::pt(0.0, 0.0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            value,
        })
        .unwrap();
        s.solve().unwrap();
        let (_, py, _) = pose(&s, 1);
        assert!((py - y).abs() < 1e-6, "value {value}: y {py}");
    }
}

#[test]
fn a_signed_line_line_distance_puts_line_b_on_the_left_of_line_a() {
    // Line b moves (body 1) or is grounded (body 0 moves instead): either way a positive
    // value ends with line b on the left of line a.
    for b_grounded in [false, true] {
        for value in [2.0, -2.0] {
            let mut s = ConstraintSystem::new();
            let (a_body, b_body) = if b_grounded { (1, 0) } else { (0, 1) };
            s.add_body(grounded(0, 0.0, 0.0));
            s.add_body(RigidBody::new(1, 0.3, 0.5, 0.1));
            s.add_constraint(Constraint2D::SignedLineLineDistance {
                geom: pair(a_body, b_body),
                a1: Local::pt(0.0, 0.0),
                a2: Local::pt(1.0, 0.0),
                b1: Local::pt(0.0, 0.0),
                b2: Local::pt(1.0, 0.0),
                value,
            })
            .unwrap();
            s.solve().unwrap();
            let (_, y, angle) = pose(&s, 1);
            assert!(angle.sin().abs() < 1e-6, "angle {angle}");
            // Body 1 carries line a when line b is grounded: line b at y = 0 sits on
            // line a's left at `value`, so line a is at -value along its own normal.
            let left = if b_grounded {
                -y * angle.cos().signum()
            } else {
                y
            };
            assert!(
                (left - value).abs() < 1e-6,
                "grounded {b_grounded} value {value}: y {y}"
            );
        }
    }
}

/// Two circles on body 0 (grounded, radius `ra`) and body 1 (free at (3, 4), variable
/// radius `rb`).
fn circle_pair(ra: f64, rb: f64) -> ConstraintSystem {
    let mut s = anchored_pair();
    s.set_radius(0, ra).unwrap();
    s.set_radius(1, rb).unwrap();
    s.set_radius_variable(1, true).unwrap();
    s
}

fn signed_circles(value: f64) -> Constraint2D {
    Constraint2D::SignedCircleDistance {
        geom: pair(0, 1),
        value,
        sqrt: [0, 0],
    }
}

#[test]
fn a_signed_circle_distance_sets_the_radius_difference() {
    let mut s = circle_pair(5.0, 2.0);
    s.add_constraint(signed_circles(1.0)).unwrap();
    s.solve().unwrap();
    assert!((s.radius(1).unwrap() - 4.0).abs() < 1e-9);
    // The radii alone are tied: the centre does not move.
    assert!(close(pose(&s, 1), (3.0, 4.0, 0.0)));
    // A difference that would leave the circle with a negative radius cannot be met:
    // the square-root row keeps the radius from crossing zero, and the radius comes back.
    let mut s = circle_pair(1.0, 0.5);
    s.add_constraint(signed_circles(1.5)).unwrap();
    assert!(s.solve().is_err());
    assert_eq!(s.radius(1), Some(0.5));
}

fn offset(a: usize, b: usize, value: f64, swap: bool) -> Constraint2D {
    Constraint2D::OffsetCircles {
        geom: pair(a, b),
        value,
        swap,
    }
}

#[test]
fn an_offset_with_a_constant_variable_makes_two_circles_concentric() {
    for (swap, rb) in [(false, 4.0), (true, 6.0)] {
        let mut s = circle_pair(5.0, 2.0);
        let h = s.add_constraint(offset(0, 1, 1.0, swap)).unwrap();
        let Some(DimVar::Own(v)) = s.dimension_variable(h.id) else {
            panic!("an offset gets a variable of the system's own");
        };
        assert_eq!(s.own_equations().value(v), Some(1.0));
        s.own_equations_mut().set_constant(v, true);
        s.solve().unwrap();
        let (x, y, _) = pose(&s, 1);
        assert!(x.hypot(y) < 1e-9, "centres apart: ({x}, {y})");
        assert!((s.radius(1).unwrap() - rb).abs() < 1e-9, "swap {swap}");
        assert_eq!(s.value(h.id), Some(1.0));
    }
}

#[test]
fn a_lone_offset_only_measures_and_reads_zero_after() {
    let mut s = circle_pair(5.0, 2.0);
    let h = s.add_constraint(offset(0, 1, 1.0, false)).unwrap();
    s.solve().unwrap();
    // Its variable drives this offset alone and no equation names it: the offset sits
    // out the solve, and the variable takes the offset's measure, zero.
    assert_eq!(pose(&s, 1), (3.0, 4.0, 0.0));
    assert_eq!(s.radius(1), Some(2.0));
    assert_eq!(s.value(h.id), Some(0.0));
}

#[test]
fn partnered_offsets_share_one_free_distance() {
    let mut s = circle_pair(5.0, 2.0);
    s.add_body(RigidBody::new(2, -3.0, 1.0, 0.0));
    s.set_radius(2, 1.0).unwrap();
    s.set_radius_variable(2, true).unwrap();
    let first = s.add_constraint(offset(0, 1, 1.0, false)).unwrap();
    let second = s
        .add_partnered_offset(offset(0, 2, 1.0, false), first.id)
        .unwrap();
    assert_eq!(
        s.dimension_variable(first.id),
        s.dimension_variable(second.id)
    );
    assert_eq!(s.own_equations().variable_count(), 1);
    s.solve().unwrap();
    // The shared variable is an unknown of the solve: both circles end concentric with
    // the first, at one radius difference.
    let d = s.value(first.id).unwrap();
    for b in [1, 2] {
        let (x, y, _) = pose(&s, b);
        assert!(x.hypot(y) < 1e-9, "body {b} apart: ({x}, {y})");
        assert!((5.0 - s.radius(b).unwrap() - d).abs() < 1e-9, "body {b}");
    }
    // A partner no variable drives is refused.
    let plain = s
        .add_constraint(Constraint2D::EqualRadii { geom: pair(1, 2) })
        .unwrap();
    assert!(matches!(
        s.add_partnered_offset(offset(0, 2, 1.0, false), plain.id),
        Err(SolverError::InvalidHandle)
    ));
}

#[test]
fn a_line_circle_tangency_puts_the_centre_a_radius_from_the_line() {
    // The x axis on grounded body 0; the circle of radius 2 on body 1 at (3, 4).
    for variable in [false, true] {
        let mut s = anchored_pair();
        s.set_radius(1, 2.0).unwrap();
        s.set_radius_variable(1, variable).unwrap();
        s.add_constraint(Constraint2D::TangentLineCircle {
            geom: pair(0, 1),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            gap: 0.0,
            tangent_point: None,
            con_type: 0,
            mode: 0,
        })
        .unwrap();
        s.solve().unwrap();
        let (_, y, _) = pose(&s, 1);
        let r = s.radius(1).unwrap();
        assert!(
            (y.abs() - r).abs() < 1e-9,
            "variable {variable}: y {y}, r {r}"
        );
        if !variable {
            // The fixed circle stays on its side of the line.
            assert!((y - 2.0).abs() < 1e-9);
        }
    }
}

#[test]
fn a_point_on_a_circle_lies_a_radius_from_the_centre() {
    // Body 1's origin onto the circle of radius 2 carried by grounded body 0.
    for variable in [false, true] {
        let mut s = anchored_pair();
        s.set_radius(0, 2.0).unwrap();
        s.set_radius_variable(0, variable).unwrap();
        s.add_constraint(Constraint2D::PointOnCircle {
            geom: pair(1, 0),
            point: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.solve().unwrap();
        let (x, y, _) = pose(&s, 1);
        let r = s.radius(0).unwrap();
        assert!((x.hypot(y) - r).abs() < 1e-9, "variable {variable}");
        if !variable {
            assert!((r - 2.0).abs() < 1e-12);
        }
    }
}

#[test]
fn two_variable_circles_become_tangent() {
    let mut s = circle_pair(1.0, 1.0);
    s.set_radius_variable(0, true).unwrap();
    s.add_constraint(Constraint2D::TangentCircles {
        geom: pair(0, 1),
        internal: false,
        gap: 0.0,
    })
    .unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let (r0, r1) = (s.radius(0).unwrap(), s.radius(1).unwrap());
    assert!((x.hypot(y) - (r0 + r1)).abs() < 1e-9, "{x} {y} {r0} {r1}");
}

fn point_distance(s: &mut ConstraintSystem, value: f64) -> usize {
    s.add_constraint(Constraint2D::PointPointDistance {
        geom: pair(0, 1),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        value,
        signed: false,
        dir: Local::pt(1.0, 0.0),
    })
    .unwrap()
    .id
}

#[test]
fn an_at_most_or_at_least_distance_moves_only_to_its_bound() {
    // Body 1 starts 5 from the grounded origin.
    for (mode, value, want) in [
        (DistanceMode::AtMost, 3.0, 3.0),
        (DistanceMode::AtMost, 10.0, 5.0),
        (DistanceMode::AtLeast, 10.0, 10.0),
        (DistanceMode::AtLeast, 2.0, 5.0),
    ] {
        let mut s = anchored_pair();
        let id = point_distance(&mut s, value);
        s.set_distance_mode(id, mode).unwrap();
        s.solve().unwrap();
        let (x, y, _) = pose(&s, 1);
        assert!(
            (x.hypot(y) - want).abs() < 1e-9,
            "{mode:?} {value}: {x} {y}"
        );
        assert_eq!(s.distance_mode(id), mode);
    }
}

#[test]
fn a_distance_bound_is_the_value_when_the_mode_was_set() {
    let mut s = anchored_pair();
    let id = point_distance(&mut s, 10.0);
    s.set_distance_mode(id, DistanceMode::AtMost).unwrap();
    s.set_value(id, 1.0).unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (3.0, 4.0, 0.0)));
}

#[test]
fn an_at_most_distance_of_value_zero_is_an_equal_distance() {
    let mut s = anchored_pair();
    let id = point_distance(&mut s, 0.0);
    s.set_distance_mode(id, DistanceMode::AtMost).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!(x.hypot(y) < 1e-9);
    assert_eq!(s.distance_mode(id), DistanceMode::Equal);
}

#[test]
fn an_at_most_point_line_distance_moves_only_to_its_bound() {
    let mut s = anchored_pair();
    let id = s
        .add_constraint(Constraint2D::PointLineDistance {
            geom: pair(1, 0),
            point: Local::pt(0.0, 0.0),
            point_body: 1,
            line1: Local::pt(0.0, 0.0),
            line1_body: 0,
            line2: Local::pt(1.0, 0.0),
            line2_body: 0,
            value: 2.0,
        })
        .unwrap()
        .id;
    s.set_distance_mode(id, DistanceMode::AtMost).unwrap();
    s.solve().unwrap();
    let (_, y, _) = pose(&s, 1);
    assert!((y - 2.0).abs() < 1e-9, "{y}");
}

#[test]
fn only_unsigned_point_distances_take_a_mode() {
    let mut s = anchored_pair();
    let id = s
        .add_constraint(Constraint2D::CoincidentPoints {
            geom: pair(0, 1),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap()
        .id;
    assert_eq!(
        s.set_distance_mode(id, DistanceMode::AtMost),
        Err(SolverError::InvalidHandle)
    );
}

#[test]
fn a_free_variable_no_equation_names_measures_its_distance() {
    let mut s = anchored_pair();
    let id = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 10.0);
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    // The distance sits out the solve; the variable takes its measure.
    assert!(close(pose(&s, 1), (3.0, 4.0, 0.0)));
    assert!((s.equations().value(a).unwrap() - 5.0).abs() < 1e-12);
    assert!(!s.equations().is_constant(a));
    assert_eq!(s.dimension_variable(id), Some(DimVar::Host(a)));
}

#[test]
fn a_constant_variable_sets_its_distance() {
    let mut s = anchored_pair();
    let id = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 10.0);
    s.equations_mut().set_constant(a, true);
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 10.0).abs() < 1e-9);
    assert_eq!(s.equations().value(a), Some(10.0));
}

#[test]
fn a_variable_shared_by_two_distances_makes_them_equal() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_body(grounded(2, 10.0, 0.0));
    let d1 = point_distance(&mut s, 1.0);
    let d2 = s
        .add_constraint(Constraint2D::PointPointDistance {
            geom: pair(1, 2),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 1.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap()
        .id;
    let (a, _) = s.equations_mut().create_variable("a", 6.0);
    s.set_dimension_variable(d1, Some(a)).unwrap();
    s.set_dimension_variable(d2, Some(a)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let va = s.equations().value(a).unwrap();
    assert!((x.hypot(y) - va).abs() < 1e-9);
    assert!(((x - 10.0).hypot(y) - va).abs() < 1e-9);
}

#[test]
fn a_variable_copies_a_constant_one_on_the_same_bodies() {
    let mut s = anchored_pair();
    let d1 = point_distance(&mut s, 1.0);
    let d2 = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 8.0);
    let (b, _) = s.equations_mut().create_variable("b", 2.0);
    s.equations_mut().set_constant(a, true);
    s.set_dimension_variable(d1, Some(a)).unwrap();
    s.set_dimension_variable(d2, Some(b)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 8.0).abs() < 1e-9);
    assert_eq!(s.equations().value(b), Some(8.0));
    assert!(!s.equations().is_constant(b));
}

#[test]
fn a_variable_the_linear_equations_determine_sets_the_distance() {
    let mut s = anchored_pair();
    let id = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 0.0);
    let (b, _) = s.equations_mut().create_variable("b", 3.0);
    s.equations_mut().set_constant(b, true);
    s.equations_mut().add_equation("a = 2*b").unwrap();
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 6.0).abs() < 1e-9);
    assert!((s.equations().value(a).unwrap() - 6.0).abs() < 1e-12);
    assert!(!s.equations().is_constant(a));
}

#[test]
fn free_variables_join_the_solve_with_their_equations() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
    s.add_body(grounded(2, 10.0, 0.0));
    let d1 = point_distance(&mut s, 1.0);
    let d2 = s
        .add_constraint(Constraint2D::PointPointDistance {
            geom: pair(1, 2),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 1.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap()
        .id;
    let (a, _) = s.equations_mut().create_variable("a", 5.0);
    let (b, _) = s.equations_mut().create_variable("b", 5.0);
    s.equations_mut().add_equation("a = b").unwrap();
    s.set_dimension_variable(d1, Some(a)).unwrap();
    s.set_dimension_variable(d2, Some(b)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let (va, vb) = (
        s.equations().value(a).unwrap(),
        s.equations().value(b).unwrap(),
    );
    assert!((va - vb).abs() < 1e-9, "{va} {vb}");
    assert!((x.hypot(y) - va).abs() < 1e-9);
    assert!(((x - 10.0).hypot(y) - vb).abs() < 1e-9);
}

#[test]
fn a_failed_solve_puts_the_variables_back() {
    // Body 2 cannot be 1 from the origin and 100 from (3, 4).
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(grounded(1, 3.0, 4.0));
    s.add_body(RigidBody::new(2, 1.0, 0.0, 0.0));
    s.add_constraint(Constraint2D::PointPointDistance {
        geom: pair(0, 2),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        value: 1.0,
        signed: false,
        dir: Local::pt(1.0, 0.0),
    })
    .unwrap();
    let d = s
        .add_constraint(Constraint2D::PointPointDistance {
            geom: pair(1, 2),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 1.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap()
        .id;
    let (a, _) = s.equations_mut().create_variable("a", 2.0);
    s.equations_mut().add_equation("a = 100").unwrap();
    s.set_dimension_variable(d, Some(a)).unwrap();
    assert!(s.solve().is_err());
    assert_eq!(s.equations().value(a), Some(2.0));
    assert!(!s.equations().is_constant(a));
}

#[test]
fn only_distances_take_a_dimension_variable() {
    let mut s = anchored_pair();
    let id = s
        .add_constraint(Constraint2D::CoincidentPoints {
            geom: pair(0, 1),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap()
        .id;
    let (a, _) = s.equations_mut().create_variable("a", 1.0);
    assert_eq!(
        s.set_dimension_variable(id, Some(a)),
        Err(SolverError::InvalidHandle)
    );
    let d = point_distance(&mut s, 1.0);
    assert_eq!(
        s.set_dimension_variable(d, Some(a + 1)),
        Err(SolverError::InvalidHandle)
    );
}

#[test]
fn a_variable_between_grounded_bodies_takes_the_measure() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(grounded(1, 3.0, 4.0));
    let id = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 1.0);
    let (b, _) = s.equations_mut().create_variable("b", 0.0);
    s.equations_mut().add_equation("a + b = 12").unwrap();
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    assert!((s.equations().value(a).unwrap() - 5.0).abs() < 1e-12);
    assert!((s.equations().value(b).unwrap() - 7.0).abs() < 1e-12);
}

#[test]
fn a_variable_takes_the_value_of_a_duplicate_distance() {
    let mut s = anchored_pair();
    point_distance(&mut s, 6.0);
    let id = point_distance(&mut s, 1.0);
    let (a, _) = s.equations_mut().create_variable("a", 1.0);
    let (b, _) = s.equations_mut().create_variable("b", 0.0);
    s.equations_mut().add_equation("a + b = 10").unwrap();
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 6.0).abs() < 1e-9);
    assert!((s.equations().value(a).unwrap() - 6.0).abs() < 1e-12);
    assert!((s.equations().value(b).unwrap() - 4.0).abs() < 1e-12);
}

/// Two distances from the grounded origin, to body 1 (at 5) and to body 2 (at 2), both
/// driven by one variable starting at `start`, the first with an at-most bound of 4.
fn bounded_pair(
    start: f64,
    constant: bool,
) -> (ConstraintSystem, usize, cw_solver::equations::VarId) {
    let mut s = anchored_pair();
    s.add_body(RigidBody::new(2, 0.0, 2.0, 0.0));
    let d1 = point_distance(&mut s, 4.0);
    s.set_distance_mode(d1, DistanceMode::AtMost).unwrap();
    let d2 = s
        .add_constraint(Constraint2D::PointPointDistance {
            geom: pair(0, 2),
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 1.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap()
        .id;
    let (a, _) = s.equations_mut().create_variable("a", start);
    s.equations_mut().set_constant(a, constant);
    s.set_dimension_variable(d1, Some(a)).unwrap();
    s.set_dimension_variable(d2, Some(a)).unwrap();
    (s, d1, a)
}

#[test]
fn a_free_variable_keeps_to_the_bound_of_its_at_most_distance() {
    let (mut s, _, a) = bounded_pair(10.0, false);
    s.solve().unwrap();
    // The distance is solved as an equal one at the variable, and the variable keeps to
    // the bound.
    let v = s.equations().value(a).unwrap();
    assert!(v <= 4.0 + 1e-9, "variable {v}");
    for b in [1, 2] {
        let (x, y, _) = pose(&s, b);
        assert!((x.hypot(y) - v).abs() < 1e-9, "body {b}");
    }
}

#[test]
fn a_constant_variable_past_its_bound_fails_the_solve() {
    let (mut s, _, a) = bounded_pair(6.0, true);
    assert!(s.solve().is_err());
    assert_eq!(s.equations().value(a), Some(6.0));
    // Inside the bound the distances simply take the variable's value.
    let (mut s, _, _) = bounded_pair(3.0, true);
    s.solve().unwrap();
    for b in [1, 2] {
        let (x, y, _) = pose(&s, b);
        assert!((x.hypot(y) - 3.0).abs() < 1e-9, "body {b}");
    }
}

fn mirrored(a: usize, b: usize) -> Constraint2D {
    // About the x axis of grounded body 0.
    Constraint2D::MirroredPoints {
        geom: pair(a, b),
        local1: Local::pt(0.0, 0.0),
        local2: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line1_body: 0,
        line2: Local::pt(1.0, 0.0),
        line2_body: 0,
        value: 0.0,
    }
}

#[test]
fn mirrored_points_on_two_bodies_end_mirror_images() {
    let mut s = anchored_pair();
    s.add_body(RigidBody::new(2, 1.0, -3.0, 0.0));
    s.add_constraint(mirrored(1, 2)).unwrap();
    s.solve().unwrap();
    let (x1, y1, _) = pose(&s, 1);
    let (x2, y2, _) = pose(&s, 2);
    assert!(
        (x1 - x2).abs() < 1e-9 && (y1 + y2).abs() < 1e-9,
        "({x1}, {y1}) ({x2}, {y2})"
    );
}

#[test]
fn a_point_on_the_line_body_pins_the_other_to_its_image() {
    // The first point is (3, 4) on the grounded line body itself.
    let mut s = anchored_pair();
    s.add_constraint(Constraint2D::MirroredPoints {
        geom: pair(0, 1),
        local1: Local::pt(3.0, 4.0),
        local2: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line1_body: 0,
        line2: Local::pt(1.0, 0.0),
        line2_body: 0,
        value: 0.0,
    })
    .unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (3.0, -4.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn mirrored_points_on_one_body_turn_and_move_that_body() {
    // Points (0, 1) and (1, 0) on body 1 at (3, 4), turned a quarter of a radian: the
    // segment ends perpendicular to the x axis with its midpoint on it.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 4.0, 0.25));
    s.add_constraint(Constraint2D::MirroredPoints {
        geom: pair(1, 1),
        local1: Local::pt(0.0, 1.0),
        local2: Local::pt(1.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line1_body: 0,
        line2: Local::pt(1.0, 0.0),
        line2_body: 0,
        value: 0.0,
    })
    .unwrap();
    s.solve().unwrap();
    let b = s.body(1).unwrap();
    let at = |x: f64, y: f64| {
        let (c, sn) = (b.angle.cos(), b.angle.sin());
        (b.x + c * x - sn * y, b.y + sn * x + c * y)
    };
    let (p1, p2) = (at(0.0, 1.0), at(1.0, 0.0));
    assert!((p1.0 - p2.0).abs() < 1e-9);
    assert!((p1.1 + p2.1).abs() < 1e-9);
}

#[test]
fn mirrored_points_on_the_line_body_are_never_met() {
    let mut s = anchored_pair();
    s.add_constraint(Constraint2D::MirroredPoints {
        geom: pair(0, 0),
        local1: Local::pt(0.0, 1.0),
        local2: Local::pt(0.0, -1.0),
        line1: Local::pt(0.0, 0.0),
        line1_body: 0,
        line2: Local::pt(1.0, 0.0),
        line2_body: 0,
        value: 0.0,
    })
    .unwrap();
    assert!(s.solve().is_err());
}

fn symmetric_circles(a: usize, b: usize) -> Constraint2D {
    Constraint2D::SymmetricCircles {
        geom: pair(a, b),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        line_body: 0,
    }
}

#[test]
fn symmetric_circles_mirror_the_centres() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, 2.0, 0.0));
    s.add_body(RigidBody::new(2, 1.5, -1.0, 0.0));
    s.set_radius(1, 0.5).unwrap();
    s.set_radius(2, 0.5).unwrap();
    s.add_constraint(symmetric_circles(1, 2)).unwrap();
    s.solve().unwrap();
    let (c1, c2) = (s.body(1).unwrap(), s.body(2).unwrap());
    assert!((c1.x - c2.x).abs() < 1e-9 && (c1.y + c2.y).abs() < 1e-9);
}

#[test]
fn symmetric_circles_with_fixed_unequal_radii_are_not_met() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, 2.0, 0.0));
    s.add_body(RigidBody::new(2, 1.5, -1.0, 0.0));
    s.set_radius(1, 0.5).unwrap();
    s.set_radius(2, 0.75).unwrap();
    s.add_constraint(symmetric_circles(1, 2)).unwrap();
    assert!(s.solve().is_err());
}

#[test]
fn symmetric_directions_end_mirror_images() {
    // Direction (1, 0) on body 1 turned 0.4 and on body 2 turned 0.1, about the x axis.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, 2.0, 0.4));
    s.add_body(RigidBody::new(2, 1.5, -1.0, 0.1));
    s.add_constraint(Constraint2D::SymmetricDirections {
        geom: pair(1, 2),
        dir1: Local::dir(1.0, 0.0),
        dir2: Local::dir(1.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        line_body: 0,
    })
    .unwrap();
    s.solve().unwrap();
    let (a1, a2) = (s.body(1).unwrap().angle, s.body(2).unwrap().angle);
    assert!((a1 + a2).abs() < 1e-9, "{a1} {a2}");
}

fn symmetric_lines(a: usize, b: usize) -> Constraint2D {
    // Each body's local x axis, about the world x axis of grounded body 0.
    Constraint2D::SymmetricLines {
        geom: pair(a, b),
        line1a: Local::pt(0.0, 0.0),
        line1b: Local::pt(1.0, 0.0),
        line2a: Local::pt(0.0, 0.0),
        line2b: Local::pt(1.0, 0.0),
        axis1: Local::pt(0.0, 0.0),
        axis2: Local::pt(1.0, 0.0),
        axis_body: 0,
    }
}

/// A body's local x axis in world terms: its origin and direction angle.
fn x_axis(s: &ConstraintSystem, i: usize) -> ((f64, f64), f64) {
    let b = s.body(i).unwrap();
    ((b.x, b.y), b.angle)
}

#[test]
fn symmetric_lines_on_two_bodies_end_mirror_images() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, 2.0, 0.4));
    s.add_body(RigidBody::new(2, 1.5, -1.0, -0.2));
    s.add_constraint(symmetric_lines(1, 2)).unwrap();
    s.solve().unwrap();
    let ((x1, y1), a1) = x_axis(&s, 1);
    let ((x2, y2), a2) = x_axis(&s, 2);
    // The second line holds the mirror image of the first line's origin, at the
    // mirrored angle (modulo a half turn).
    let (mx, my) = (x1, -y1);
    let off = (mx - x2) * a2.sin() - (my - y2) * a2.cos();
    assert!(off.abs() < 1e-9, "{off}");
    let turn = (a1 + a2).rem_euclid(std::f64::consts::PI);
    assert!(turn.min(std::f64::consts::PI - turn) < 1e-9, "{a1} {a2}");
}

#[test]
fn symmetric_crossing_lines_on_one_body_put_their_bisector_on_the_axis() {
    // Lines at ±0.5 rad through (1, 0) of body 1, which starts turned and moved.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.5, 1.0, 0.3));
    let (c, sn) = (0.5f64.cos(), 0.5f64.sin());
    s.add_constraint(Constraint2D::SymmetricLines {
        geom: pair(1, 1),
        line1a: Local::pt(1.0, 0.0),
        line1b: Local::pt(1.0 + c, sn),
        line2a: Local::pt(1.0, 0.0),
        line2b: Local::pt(1.0 + c, -sn),
        axis1: Local::pt(0.0, 0.0),
        axis2: Local::pt(1.0, 0.0),
        axis_body: 0,
    })
    .unwrap();
    s.solve().unwrap();
    let b = s.body(1).unwrap();
    // The crossing (1, 0) and the bisector direction (1, 0) land on the x axis.
    assert!((b.y + b.angle.sin()).abs() < 1e-9, "{} {}", b.y, b.angle);
    assert!(b.angle.sin().abs() < 1e-9, "{}", b.angle);
}

fn ellipse_2_1() -> cw_solver::geom::Ellipse {
    use cw_solver::geom::{Ellipse, V2};
    Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), 2.0, 1.0)
}

#[test]
fn a_point_on_an_ellipse_lands_on_it() {
    // Body 1's origin starts at (3, 2) off the ellipse x²/4 + y² = 1 of grounded body 0.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 2.0, 0.0));
    s.add_constraint(Constraint2D::PointOnEllipse {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        ellipse: ellipse_2_1(),
        param: 0,
        fixed: false,
    })
    .unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x * x / 4.0 + y * y - 1.0).abs() < 1e-9, "({x}, {y})");
}

#[test]
fn a_point_on_an_ellipse_at_a_fixed_parameter_lands_where_it_started_closest() {
    // The parameter is taken once, at the ellipse point closest to the point, and then
    // held: body 1 moves onto that ellipse point even after the point is moved elsewhere.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 2.0, 0.0));
    s.add_constraint(Constraint2D::PointOnEllipse {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        ellipse: ellipse_2_1(),
        param: 0,
        fixed: true,
    })
    .unwrap();
    let t = ellipse_2_1().closest_param(cw_solver::geom::V2::new(3.0, 2.0), 0.0);
    let e = ellipse_2_1().point(t);
    let b = s.body_mut(1).unwrap();
    b.x = -3.0;
    b.y = -2.0;
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!(
        (x - e.x).abs() < 1e-9 && (y - e.y).abs() < 1e-9,
        "({x}, {y}) vs {e:?}"
    );
}

#[test]
fn a_circle_tangency_gap_sets_the_centre_distance() {
    // Radii 1 and 2, centres 4 apart: an external tangency with gap 0.5 ends with the
    // centres r1 + r2 − gap apart.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 4.0, 0.5, 0.0));
    s.set_radius(0, 1.0).unwrap();
    s.set_radius(1, 2.0).unwrap();
    s.add_constraint(Constraint2D::TangentCircles {
        geom: pair(0, 1),
        internal: false,
        gap: 0.5,
    })
    .unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 2.5).abs() < 1e-9, "({x}, {y})");
}

#[test]
fn a_line_circle_tangency_gap_keeps_the_circle_off_the_line() {
    // Radius 2 below the x axis of grounded body 0: gap 0.5 ends with the centre 1.5 below.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, -4.0, 0.0));
    s.set_radius(1, 2.0).unwrap();
    s.add_constraint(Constraint2D::TangentLineCircle {
        geom: pair(0, 1),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        gap: 0.5,
        tangent_point: None,
        con_type: 0,
        mode: 0,
    })
    .unwrap();
    s.solve().unwrap();
    let (_, y, _) = pose(&s, 1);
    assert!((y + 1.5).abs() < 1e-9, "{y}");
}

#[test]
fn a_line_circle_tangency_gap_with_a_variable_radius_holds_the_radius_offset() {
    // The circle may only grow or shrink: grounded centre (1, −4) with variable radius 2
    // and gap 0.5 below the x axis ends with radius 4.5.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(grounded(1, 1.0, -4.0));
    s.set_radius(1, 2.0).unwrap();
    s.set_radius_variable(1, true).unwrap();
    s.add_constraint(Constraint2D::TangentLineCircle {
        geom: pair(0, 1),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        gap: 0.5,
        tangent_point: None,
        con_type: 0,
        mode: 0,
    })
    .unwrap();
    s.solve().unwrap();
    let r = s.radius(1).unwrap();
    assert!((r - 4.5).abs() < 1e-9, "{r}");
}

/// A grounded x axis (body 0), a free circle of radius `r` at (2, 3) (body 1) and a point
/// body at `tp` (body 2, grounded or free).
fn tangent_point_system(r: f64, tp: (f64, f64), tp_grounded: bool) -> ConstraintSystem {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.0, 3.0, 0.0));
    s.set_radius(1, r).unwrap();
    s.add_body(if tp_grounded {
        grounded(2, tp.0, tp.1)
    } else {
        RigidBody::new(2, tp.0, tp.1, 0.0)
    });
    s
}

fn tangency_at_point(gap: f64) -> Constraint2D {
    Constraint2D::TangentLineCircle {
        geom: pair(0, 1),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        gap,
        tangent_point: Some((2, Local::pt(0.0, 0.0))),
        con_type: 0,
        mode: 0,
    }
}

#[test]
fn a_line_circle_tangency_touches_at_its_tangent_point() {
    // Radius 1 above the x axis, tangent point grounded at (5, 0): the centre ends at (5, 1).
    let mut s = tangent_point_system(1.0, (5.0, 0.0), true);
    s.add_constraint(tangency_at_point(0.0)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    assert!((x - 5.0).abs() < 1e-9 && (y - 1.0).abs() < 1e-9, "{x} {y}");
}

#[test]
fn a_variable_radius_tangency_keeps_the_centre_over_its_tangent_point() {
    // The centre stays on the normal through the tangent point (5, 0) and the radius
    // follows the centre's height.
    let mut s = tangent_point_system(1.0, (5.0, 0.0), true);
    s.set_radius_variable(1, true).unwrap();
    s.add_constraint(tangency_at_point(0.0)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let r = s.radius(1).unwrap();
    assert!(
        (x - 5.0).abs() < 1e-9 && (y - r).abs() < 1e-9,
        "{x} {y} {r}"
    );
}

#[test]
fn a_tangency_gap_holds_the_centre_and_the_crossing_at_the_tangent_point() {
    // Radius 2 and gap 0.5. The helper holds the centre and the point `s = √1.75` back
    // along the line from the tangent point's foot, at the distance they had at the build:
    // from a circle touching the line over the grounded tangent point (2, 0), the centre
    // drops to 1.5 and the circle passes through the tangent point.
    let mut s = tangent_point_system(2.0, (2.0, 0.0), true);
    s.body_mut(1).unwrap().y = 2.0;
    s.add_constraint(tangency_at_point(0.5)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let to_point = ((x - 2.0).powi(2) + y * y).sqrt();
    assert!(
        (y - 1.5).abs() < 1e-9 && (to_point - 2.0).abs() < 1e-9,
        "{x} {y}"
    );
}

#[test]
fn a_tangency_gap_keeps_the_helper_distance_from_a_start_off_the_line() {
    // From the centre (2, 3) and the tangent point (4, 0), the helper keeps the centre
    // √(0.6771² + 2.5²) from the tangent point, the centre 1.5 above the line.
    let mut s = tangent_point_system(2.0, (4.0, 0.0), true);
    s.add_constraint(tangency_at_point(0.5)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    let t = 4.0 - 1.75f64.sqrt();
    let held = ((t - 2.0).powi(2) + 2.5f64.powi(2)).sqrt();
    let to_point = ((x - 4.0).powi(2) + y * y).sqrt();
    assert!(
        (y - 1.5).abs() < 1e-9 && (to_point - held).abs() < 1e-9,
        "{x} {y}"
    );
}

#[test]
fn radii_held_fixed_put_a_free_tangent_point_on_the_line_and_the_circle() {
    // With the radii held fixed by the solve mode and the tangent point's body free and
    // otherwise unconstrained, the point ends on the line and on the circle.
    let mut s = tangent_point_system(1.0, (6.0, 1.0), false);
    s.set_solve_mode(solve_mode::RADII_AS_FIXED);
    s.add_constraint(tangency_at_point(0.0)).unwrap();
    s.solve().unwrap();
    let (cx, cy, _) = pose(&s, 1);
    let (px, py, _) = pose(&s, 2);
    let to_centre = ((px - cx).powi(2) + (py - cy).powi(2)).sqrt();
    assert!(
        py.abs() < 1e-9 && (to_centre - 1.0).abs() < 1e-9,
        "{px} {py}"
    );
    assert!((cy - 1.0).abs() < 1e-9, "{cy}");
}

/// A grounded x axis (body 0) and a circle of radius `r` (body 1) at `c`, grounded or free.
fn line_and_circle(r: f64, c: (f64, f64), circle_grounded: bool) -> ConstraintSystem {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(if circle_grounded {
        grounded(1, c.0, c.1)
    } else {
        RigidBody::new(1, c.0, c.1, 0.0)
    });
    s.set_radius(1, r).unwrap();
    s
}

fn tangency_kind(gap: f64, con_type: u8, mode: u8) -> Constraint2D {
    Constraint2D::TangentLineCircle {
        geom: pair(0, 1),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        gap,
        tangent_point: None,
        con_type,
        mode,
    }
}

#[test]
fn construction_one_keeps_the_circle_the_gap_clear_of_the_line() {
    let mut s = line_and_circle(1.0, (2.0, 3.0), false);
    s.add_constraint(tangency_kind(0.5, 1, 0)).unwrap();
    s.solve().unwrap();
    assert!((pose(&s, 1).1 - 1.5).abs() < 1e-9);
}

#[test]
fn construction_two_puts_the_centre_the_gap_less_the_radius_from_the_line() {
    let mut s = line_and_circle(1.0, (2.0, 3.0), false);
    s.add_constraint(tangency_kind(3.0, 2, 0)).unwrap();
    s.solve().unwrap();
    assert!((pose(&s, 1).1 - 2.0).abs() < 1e-9);
}

#[test]
fn variable_radius_constructions_measure_from_the_line_moved_by_the_gap() {
    // Construction 1: the line moved 0.5 toward the centre (1, 4), radius 3.5.
    let mut s = line_and_circle(2.0, (1.0, 4.0), true);
    s.set_radius_variable(1, true).unwrap();
    s.add_constraint(tangency_kind(0.5, 1, 0)).unwrap();
    s.solve().unwrap();
    assert!((s.radius(1).unwrap() - 3.5).abs() < 1e-9);
    // Construction 2: against the reverse of the line moved 6 up, radius 2.
    let mut s = line_and_circle(1.0, (1.0, 4.0), true);
    s.set_radius_variable(1, true).unwrap();
    s.add_constraint(tangency_kind(6.0, 2, 0)).unwrap();
    s.solve().unwrap();
    assert!((s.radius(1).unwrap() - 2.0).abs() < 1e-9);
}

#[test]
fn a_construction_one_gap_variable_measures_from_the_circle_point_nearest_the_line() {
    // The variable is fixed by its equation: the centre ends r + a above the line.
    let mut s = line_and_circle(1.0, (2.0, 3.0), false);
    let id = s.add_constraint(tangency_kind(0.0, 1, 0)).unwrap().id;
    let (a, _) = s.equations_mut().create_variable("a", 0.0);
    s.equations_mut().add_equation("a = 0.5").unwrap();
    s.set_dimension_variable(id, Some(a)).unwrap();
    s.solve().unwrap();
    assert!((pose(&s, 1).1 - 1.5).abs() < 1e-9, "{:?}", pose(&s, 1));
}

#[test]
fn construction_four_keeps_the_stick_on_the_line_normal() {
    // The centre straight above its foot: the plain tangency.
    let mut s = line_and_circle(1.0, (2.0, 3.0), false);
    s.add_constraint(tangency_kind(0.0, 4, 0)).unwrap();
    s.solve().unwrap();
    assert!((pose(&s, 1).1 - 1.0).abs() < 1e-9);
}

#[test]
fn an_at_least_tangency_lets_the_circle_stay_off_the_line() {
    // Mode 2 bounds the stick foot's distance from the line through it: a circle clear
    // of the line keeps its place.
    let mut s = line_and_circle(1.0, (2.0, 3.0), false);
    s.add_constraint(tangency_kind(0.0, 0, 2)).unwrap();
    s.solve().unwrap();
    let (x, y, _) = pose(&s, 1);
    // The stick and the centre share the move: the centre drops to 2, still clear.
    assert!((x - 2.0).abs() < 1e-9 && (y - 2.0).abs() < 1e-9, "{x} {y}");
}

fn polyline_l() -> cw_solver::geom::Polyline {
    use cw_solver::geom::V2;
    cw_solver::geom::Polyline::new(
        vec![V2::new(0.0, 0.0), V2::new(4.0, 0.0), V2::new(4.0, 4.0)],
        false,
    )
}

#[test]
fn a_point_on_a_polyline_snaps_to_its_closest_point() {
    // The parameter moves to the closest point (2, 0) before the solve; the point follows.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.0, 1.0, 0.0));
    s.add_constraint(Constraint2D::PointOnPolyline {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        polyline: polyline_l(),
        param: 0,
        bias: None,
    })
    .unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (2.0, 0.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn a_point_on_a_polyline_keeps_its_parameter_within_the_tolerance() {
    // A point already on the polyline at the bias keeps the bias parameter: nothing
    // moves.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 4.0, 2.0, 0.0));
    s.add_constraint(Constraint2D::PointOnPolyline {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        polyline: polyline_l(),
        param: 0,
        bias: Some(Local::pt(4.0, 2.0)),
    })
    .unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (4.0, 2.0, 0.0)), "{:?}", pose(&s, 1));
}

fn arch() -> cw_solver::geom::BSpline {
    use cw_solver::geom::V2;
    cw_solver::geom::BSpline {
        degree: 2,
        knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        points: vec![V2::new(0.0, 0.0), V2::new(2.0, 2.0), V2::new(4.0, 0.0)],
        weights: vec![],
        periodic: false,
    }
}

#[test]
fn the_closest_b_spline_parameter_refines_the_best_sample() {
    // Above the apex of a symmetric arch the closest point is the apex, at t = 0.5.
    let t = arch().closest_param(cw_solver::geom::V2::new(2.0, 3.0), 0.0, 1e-8);
    assert!((t - 0.5).abs() < 1e-9, "{t}");
    // Off to the side, the Newton steps move off the sampled parameter onto the foot.
    let q = cw_solver::geom::V2::new(1.0, 1.5);
    let t = arch().closest_param(q, 0.0, 1e-8);
    let [c, d1, _] = arch().eval(t, 1e-8);
    assert!(c.minus(q).dot(d1).abs() < 1e-7, "{t}");
}

#[test]
fn a_point_on_a_b_spline_ends_on_the_curve() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.0, 3.0, 0.0));
    let h = s
        .add_constraint(Constraint2D::PointOnBSpline {
            geom: pair(1, 0),
            point: Local::pt(0.0, 0.0),
            curve: arch(),
            param: 0,
            bias: Local::pt(2.0, 3.0),
            fixed: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The parameter starts at the apex and the point moves straight down onto it.
    assert!(close(pose(&s, 1), (2.0, 1.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn a_pinned_point_on_a_b_spline_goes_to_its_fraction_of_the_range() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 1.0, 0.0));
    s.add_constraint(Constraint2D::PointOnBSpline {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        curve: arch(),
        param: 0,
        bias: Local::pt(0.0, 0.0),
        fixed: Some(1.0),
    })
    .unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (4.0, 0.0, 0.0)), "{:?}", pose(&s, 1));
}

/// A host curve: the circle of radius 2 about the origin, by angle.
#[derive(Clone, Debug)]
struct HostRing;

impl cw_solver::geom::HostCurve for HostRing {
    fn eval(&self, t: f64) -> [cw_solver::geom::V2<f64>; 3] {
        use cw_solver::geom::V2;
        let (s, c) = t.sin_cos();
        [
            V2::new(2.0 * c, 2.0 * s),
            V2::new(-2.0 * s, 2.0 * c),
            V2::new(-2.0 * c, -2.0 * s),
        ]
    }
    fn range(&self) -> (f64, f64) {
        (0.0, 2.0 * std::f64::consts::PI)
    }
    fn box_clone(&self) -> Box<dyn cw_solver::geom::HostCurve> {
        Box::new(self.clone())
    }
}

#[test]
fn a_point_on_a_host_curve_ends_on_the_curve() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 0.5, 0.0));
    let h = s
        .add_constraint(Constraint2D::PointOnCurve {
            geom: pair(1, 0),
            point: Local::pt(0.0, 0.0),
            curve: Box::new(HostRing),
            param: 0,
            bias: Local::pt(3.0, 0.5),
            fixed: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 2.0).abs() < 1e-7, "{x} {y}");
}

#[test]
fn a_pinned_point_on_a_host_curve_goes_to_its_parameter() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 1.0, 1.0, 0.0));
    s.add_constraint(Constraint2D::PointOnCurve {
        geom: pair(1, 0),
        point: Local::pt(0.0, 0.0),
        curve: Box::new(HostRing),
        param: 0,
        bias: Local::pt(0.0, 0.0),
        fixed: Some(std::f64::consts::FRAC_PI_2),
    })
    .unwrap();
    s.solve().unwrap();
    assert!(close(pose(&s, 1), (0.0, 2.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn the_ellipse_point_with_a_tangent_parallel_to_a_line_is_the_nearer_one() {
    use cw_solver::geom::{Ellipse, V2};
    let e = Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), 3.0, 2.0);
    // A horizontal line above: the top vertex.
    let t = e.closest_param_to_line(V2::new(0.0, 5.0), V2::new(1.0, 0.0));
    assert!((t - std::f64::consts::FRAC_PI_2).abs() < 1e-12, "{t}");
    // A vertical line on the left: the left vertex.
    let t = e.closest_param_to_line(V2::new(-7.0, 0.0), V2::new(0.0, 1.0));
    assert!((t - std::f64::consts::PI).abs() < 1e-12, "{t}");
    // The line x + y = 20: the tangent there runs along (1, −1).
    let t = e.closest_param_to_line(V2::new(10.0, 10.0), V2::new(1.0, -1.0));
    let tan = e.tangent(t);
    assert!(tan.cross(V2::new(1.0, -1.0)).abs() < 1e-9, "{t}");
    assert!(e.point(t).x > 0.0 && e.point(t).y > 0.0, "{t}");
}

#[test]
fn a_line_through_a_point_on_an_ellipse_turns_onto_the_normal() {
    // Ellipse 3 × 2 at the origin, its vertex (3, 0) marked by a grounded point; the line
    // passes through that point and turns onto the normal there (the x axis).
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 0.0, 0.3));
    s.add_body(grounded(2, 3.0, 0.0));
    s.add_constraint(Constraint2D::PointOnLine {
        geom: pair(2, 1),
        point: Local::pt(0.0, 0.0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
    })
    .unwrap();
    let h = s
        .add_constraint(Constraint2D::PerpendicularLineEllipse {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            ellipse: cw_solver::geom::Ellipse::new(
                cw_solver::geom::V2::new(0.0, 0.0),
                cw_solver::geom::V2::new(1.0, 0.0),
                3.0,
                2.0,
            ),
            mate: Some((2, Local::pt(0.0, 0.0))),
            angle: 0.0,
            aux: [0, 0],
            linked: false,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (_, y, a) = pose(&s, 1);
    assert!(a.sin().abs() < 1e-7 && y.abs() < 1e-7, "{:?}", pose(&s, 1));
}

#[test]
fn a_line_perpendicular_to_a_b_spline_starts_on_it_across_the_tangent() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.2, 1.5, 0.2));
    let h = s
        .add_constraint(Constraint2D::PerpendicularLineBSpline {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(0.0, 1.0),
            curve: arch(),
            param: 0,
            bias: Local::pt(2.2, 1.5),
            fixed: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The line's first point is on the arch (y = x − x²/4) and the line runs along the
    // normal there.
    let (x, y, a) = pose(&s, 1);
    assert!((y - (x - x * x / 4.0)).abs() < 1e-7, "{:?}", pose(&s, 1));
    let tangent = (1.0, 1.0 - x / 2.0);
    let dir = (-a.sin(), a.cos());
    assert!((tangent.0 * dir.0 + tangent.1 * dir.1).abs() < 1e-7);
}

#[test]
fn a_line_perpendicular_to_a_host_curve_turns_onto_the_normal() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 2.5, 0.3, 0.4));
    let h = s
        .add_constraint(Constraint2D::PerpendicularLineCurve {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            curve: Box::new(HostRing),
            param: 0,
            bias: Local::pt(2.5, 0.3),
            fixed: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The ring point the build took stays where it was; the line passes through it along
    // the radius.
    let t = 0.3f64.atan2(2.5);
    let (px, py) = (2.0 * t.cos(), 2.0 * t.sin());
    let (x, y, a) = pose(&s, 1);
    let dir = (a.cos(), a.sin());
    assert!(
        ((px - x) * dir.1 - (py - y) * dir.0).abs() < 1e-7,
        "{:?}",
        pose(&s, 1)
    );
    assert!((dir.0 * py - dir.1 * px).abs() < 1e-7, "{:?}", pose(&s, 1));
}

fn oval() -> cw_solver::geom::Ellipse {
    use cw_solver::geom::V2;
    cw_solver::geom::Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), 3.0, 2.0)
}

fn tangent_line_ellipse() -> Constraint2D {
    Constraint2D::TangentLineEllipse {
        geom: pair(1, 0),
        line1: Local::pt(0.0, 0.0),
        line2: Local::pt(1.0, 0.0),
        ellipse: oval(),
        use_bias: false,
        bias: Local::pt(0.0, 0.0),
        angle: 0.0,
        aux: [0, 0],
        linked: false,
    }
}

/// The distance from the line of body 1 (its x axis) to the ellipse point where the
/// tangent runs along it.
fn line_off_ellipse(s: &ConstraintSystem) -> f64 {
    use cw_solver::geom::V2;
    let (x, y, a) = pose(s, 1);
    let d = V2::new(a.cos(), a.sin());
    let t = oval().closest_param_to_line(V2::new(x, y), d);
    let e = oval().point(t);
    e.minus(V2::new(x, y)).cross(d).abs()
}

#[test]
fn a_line_tangent_to_an_ellipse_touches_it() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.0, 2.5, 0.1));
    let h = s.add_constraint(tangent_line_ellipse()).unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    assert!(line_off_ellipse(&s) < 1e-7, "{:?}", pose(&s, 1));
}

#[test]
fn a_tangency_through_a_point_on_the_ellipse_shares_its_parameter() {
    // A point on the ellipse and on the line links the tangency: its foot rows drop and
    // the point's parameter is the tangency's.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.0, 2.5, 0.1));
    s.add_body(RigidBody::new(2, 0.5, 2.2, 0.0));
    s.add_constraint(Constraint2D::PointLineDistance {
        geom: pair(2, 1),
        point: Local::pt(0.0, 0.0),
        point_body: 2,
        line1: Local::pt(0.0, 0.0),
        line1_body: 1,
        line2: Local::pt(1.0, 0.0),
        line2_body: 1,
        value: 0.0,
    })
    .unwrap();
    s.add_constraint(Constraint2D::PointOnEllipse {
        geom: pair(2, 0),
        point: Local::pt(0.0, 0.0),
        ellipse: oval(),
        param: 0,
        fixed: false,
    })
    .unwrap();
    let h = s.add_constraint(tangent_line_ellipse()).unwrap();
    s.solve().unwrap();
    assert!(matches!(
        s.constraint(h.id),
        Some(Constraint2D::TangentLineEllipse { linked: true, .. })
    ));
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    assert!(line_off_ellipse(&s) < 1e-7, "{:?}", pose(&s, 1));
}

fn tangent_circle_ellipse(tangent_point: Option<(usize, Local)>) -> Constraint2D {
    Constraint2D::TangentCircleEllipse {
        geom: pair(1, 0),
        ellipse: oval(),
        bias: Local::pt(3.0, 0.0),
        angle: 0.0,
        tangent_point,
        anchor: None,
        aux: [0],
    }
}

#[test]
fn the_safe_newton_finds_a_bracketed_root_and_flags_a_missing_one() {
    use cw_solver::geom::rtsafe;
    let f = |x: f64| (x * x - 2.0, 2.0 * x);
    let r = rtsafe(f, 0.0, 3.0, 1e-12);
    assert!((r - 2f64.sqrt()).abs() < 1e-12, "{r}");
    // No sign change: one below the lower end.
    assert_eq!(rtsafe(f, 2.0, 3.0, 1e-12), 1.0);
}

#[test]
fn the_ellipse_point_nearest_a_circle_faces_it() {
    use cw_solver::geom::V2;
    // A unit circle centred at (6, 0) right of the 3 × 2 ellipse: the vertex (3, 0).
    let t = oval().closest_param_to_circle(V2::new(6.0, 0.0), 1.0);
    let e = oval().point(t);
    assert!((e.x - 3.0).abs() < 1e-6 && e.y.abs() < 1e-6, "{e:?}");
    // The foot of (0, 5) near the top: the top vertex.
    let u = oval().foot_param_near(V2::new(0.0, 5.0), 1.4, 1e-12);
    assert!((u - std::f64::consts::FRAC_PI_2).abs() < 1e-9, "{u}");
}

#[test]
fn a_circle_tangent_to_an_ellipse_touches_it_from_outside() {
    use cw_solver::geom::V2;
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 4.5, 0.7, 0.0));
    s.set_radius(1, 1.0).unwrap();
    let h = s.add_constraint(tangent_circle_ellipse(None)).unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The centre is one radius from its closest ellipse point.
    let (x, y, _) = pose(&s, 1);
    let c = V2::new(x, y);
    let e = oval().point(oval().closest_param(c, 0.0));
    assert!((e.minus(c).len() - 1.0).abs() < 1e-7, "({x}, {y})");
}

#[test]
fn a_tangent_point_is_held_at_the_ellipse_point_of_the_first_solve() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 4.5, 0.7, 0.0));
    s.add_body(RigidBody::new(2, 3.2, 0.4, 0.0));
    s.set_radius(1, 1.0).unwrap();
    let h = s
        .add_constraint(tangent_circle_ellipse(Some((2, Local::pt(0.0, 0.0)))))
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (x, y, _) = pose(&s, 2);
    assert!((x * x / 9.0 + y * y / 4.0 - 1.0).abs() < 1e-7, "({x}, {y})");
}

#[test]
fn the_nearest_points_of_two_ellipses_face_each_other() {
    use cw_solver::geom::{Ellipse, V2};
    let small = Ellipse::new(V2::new(7.0, 0.0), V2::new(1.0, 0.0), 2.0, 1.0);
    let (t1, t2) = oval().closest_params_to_ellipse(&small, 1.0, 1.0);
    let (p, q) = (oval().point(t1), small.point(t2));
    assert!((p.x - 3.0).abs() < 1e-6 && p.y.abs() < 1e-6, "{p:?}");
    assert!((q.x - 5.0).abs() < 1e-6 && q.y.abs() < 1e-6, "{q:?}");
}

#[test]
fn two_tangent_ellipses_touch() {
    use cw_solver::geom::{Ellipse, V2};
    let small = Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), 2.0, 1.0);
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.6, 0.4, 0.2));
    let h = s
        .add_constraint(Constraint2D::TangentEllipses {
            geom: pair(0, 1),
            ellipse1: oval(),
            ellipse2: small,
            bias1: Local::pt(3.0, 0.0),
            bias2: Local::pt(-2.0, 0.0),
            angle: 0.0,
            aux: [0, 0, 0],
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The moved ellipse in world coordinates is within reach of the fixed one.
    let (x, y, a) = pose(&s, 1);
    let (c, sn) = (a.cos(), a.sin());
    let world = Ellipse::new(V2::new(x, y), V2::new(c, sn), 2.0, 1.0);
    let (t1, t2) = oval().closest_params_to_ellipse(&world, 0.0, std::f64::consts::PI);
    assert!(
        oval().point(t1).minus(world.point(t2)).len() < 1e-6,
        "({x}, {y}, {a})"
    );
}

/// The x axis of its body as a host curve, `t ∈ [−10, 10]`.
#[derive(Clone, Debug, PartialEq)]
struct HostAxis;

impl cw_solver::geom::HostCurve for HostAxis {
    fn eval(&self, t: f64) -> [cw_solver::geom::V2<f64>; 3] {
        use cw_solver::geom::V2;
        [V2::new(t, 0.0), V2::new(1.0, 0.0), V2::new(0.0, 0.0)]
    }
    fn range(&self) -> (f64, f64) {
        (-10.0, 10.0)
    }
    fn box_clone(&self) -> Box<dyn cw_solver::geom::HostCurve> {
        Box::new(self.clone())
    }
}

#[test]
fn a_circle_tangent_to_a_host_curve_touches_it() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.5, 0.4, 0.0));
    s.set_radius(1, 1.0).unwrap();
    let h = s
        .add_constraint(Constraint2D::TangentCircleCurve {
            geom: pair(1, 0),
            curve: Box::new(HostRing),
            bias: Local::pt(2.0, 0.0),
            aux: [0],
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (x, y, _) = pose(&s, 1);
    assert!((x.hypot(y) - 3.0).abs() < 1e-7, "({x}, {y})");
}

#[test]
fn a_host_line_tangent_to_a_host_ring_runs_along_it() {
    // The axis of body 1 runs leftward at height 2.5, the way the ring's tangent at its
    // top runs: the tangency brings the axis onto the ring.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.3, 2.5, std::f64::consts::PI));
    let h = s
        .add_constraint(Constraint2D::TangentCurves {
            geom: pair(1, 0),
            curve1: Box::new(HostAxis),
            curve2: Box::new(HostRing),
            bias1: Local::pt(0.3, 0.0),
            bias2: Local::pt(0.0, 2.0),
            aux: [0, 0, 0],
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The axis ends 2 from the ring's centre.
    let (x, y, a) = pose(&s, 1);
    let off = (a.cos() * -y - a.sin() * -x).abs();
    assert!((off - 2.0).abs() < 1e-7, "({x}, {y}, {a})");
}

#[test]
fn a_host_line_tangent_to_an_ellipse_rests_on_it() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.2, 2.6, 0.05));
    let h = s
        .add_constraint(Constraint2D::TangentEllipseCurve {
            geom: pair(0, 1),
            ellipse: oval(),
            curve: Box::new(HostAxis),
            bias: Local::pt(0.0, 2.0),
            aux: [0, 0, 0],
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The axis is tangent: its distance from the ellipse point where the tangent runs
    // along it is zero.
    assert!(line_off_ellipse(&s) < 1e-7, "{:?}", pose(&s, 1));
}

#[test]
fn a_line_tangent_to_a_host_curve_runs_along_its_tangent() {
    // The line of body 1 runs leftward above the ring, the way the ring's tangent runs at
    // its top: it ends on the ring point the build took, along the tangent there.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.3, 2.6, std::f64::consts::PI));
    let h = s
        .add_constraint(Constraint2D::TangentLineCurve {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            curve: Box::new(HostRing),
            param: 0,
            bias: Local::pt(0.0, 2.0),
            fixed: None,
            value: 0.0,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (x, y, a) = pose(&s, 1);
    let off = (a.cos() * -y - a.sin() * -x).abs();
    assert!((off - 2.0).abs() < 1e-7, "({x}, {y}, {a})");
}

#[test]
fn a_line_tangent_to_a_grounded_b_spline_meets_it_at_unit_scaled_derivative() {
    // The scale is 1/|C'| at the apex, so the direction row holds the parameter there:
    // the line's bias foot lands on the apex with the line along the tangent.
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.0, 1.3, 0.0));
    let h = s
        .add_constraint(Constraint2D::TangentLineBSpline {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            curve: arch(),
            aux: [0; 3],
            bias: Local::pt(2.0, 1.3),
            foot: Local::pt(0.0, 0.0),
            end_bias: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    assert!(close(pose(&s, 1), (0.0, 1.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn a_b_spline_on_a_free_body_moves_its_apex_onto_a_grounded_tangent_line() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.0, 0.4, 0.0));
    let h = s
        .add_constraint(Constraint2D::TangentLineBSpline {
            geom: pair(0, 1),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            curve: arch(),
            aux: [0; 3],
            bias: Local::pt(2.0, 0.5),
            foot: Local::pt(0.0, 0.0),
            end_bias: None,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    assert!(close(pose(&s, 1), (0.0, -1.0, 0.0)), "{:?}", pose(&s, 1));
}

#[test]
fn a_line_tangent_at_a_b_spline_end_runs_through_the_end_control_points() {
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 0.3, 0.1, 0.0));
    let h = s
        .add_constraint(Constraint2D::TangentLineBSpline {
            geom: pair(1, 0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
            curve: arch(),
            aux: [0; 3],
            bias: Local::pt(0.3, 0.1),
            foot: Local::pt(0.0, 0.0),
            end_bias: Some(Local::pt(0.1, 0.0)),
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // The first end: the line runs through (0, 0) and (2, 2).
    let (x, y, a) = pose(&s, 1);
    let dir = (a.cos(), a.sin());
    assert!((dir.0 - dir.1).abs() < 1e-7, "{:?}", pose(&s, 1));
    assert!((x * dir.1 - y * dir.0).abs() < 1e-7, "{:?}", pose(&s, 1));
}

#[test]
fn equal_ellipses_with_fixed_radii_are_met_only_by_their_sizes() {
    use cw_solver::geom::{Ellipse, V2};
    let e = |a: f64, b: f64| Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), a, b);
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 3.0, 1.0, 0.4));
    let h = s
        .add_constraint(Constraint2D::EqualEllipses {
            geom: pair(0, 1),
            ellipse1: e(2.0, 1.0),
            ellipse2: e(2.0, 1.0),
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    // Nothing moves: the constraint has no equation rows.
    assert!(close(pose(&s, 1), (3.0, 1.0, 0.4)), "{:?}", pose(&s, 1));
    let mut f = ConstraintSystem::new();
    f.add_body(grounded(0, 0.0, 0.0));
    f.add_body(RigidBody::new(1, 3.0, 1.0, 0.4));
    f.add_constraint(Constraint2D::EqualEllipses {
        geom: pair(0, 1),
        ellipse1: e(2.0, 1.0),
        ellipse2: e(2.5, 1.0),
    })
    .unwrap();
    assert!(f.solve().is_err());
}

#[test]
fn symmetric_ellipses_mirror_the_centre_and_the_major_axis() {
    use cw_solver::geom::{Ellipse, V2};
    let e = Ellipse::new(V2::new(0.0, 0.0), V2::new(1.0, 0.0), 2.0, 1.0);
    let mut s = ConstraintSystem::new();
    s.add_body(grounded(0, 0.0, 0.0));
    s.add_body(RigidBody::new(1, 5.0, 0.4, 0.3));
    s.add_body(grounded(2, 0.0, 0.0));
    let h = s
        .add_constraint(Constraint2D::SymmetricEllipses {
            geom: pair(0, 1),
            ellipse1: e,
            ellipse2: e,
            line1: Local::pt(3.0, 0.0),
            line2: Local::pt(3.0, 1.0),
            line_body: 2,
        })
        .unwrap();
    s.solve().unwrap();
    assert_eq!(s.check_constraint(h.id), ConstraintStatus::Solved);
    let (x, y, a) = pose(&s, 1);
    assert!(
        (x - 6.0).abs() < 1e-7 && y.abs() < 1e-7,
        "{:?}",
        pose(&s, 1)
    );
    assert!(a.sin().abs() < 1e-7, "{:?}", pose(&s, 1));
}

/// A point held on the line through `on` along `along` of body `line`, at distance zero.
fn on_line(point: usize, line: usize, along: (f64, f64)) -> Constraint2D {
    Constraint2D::PointLineDistance {
        geom: pair(point, line),
        point: Local::pt(0.0, 0.0),
        point_body: point,
        line1: Local::pt(0.0, 0.0),
        line1_body: line,
        line2: Local::pt(along.0, along.1),
        line2_body: line,
        value: 0.0,
    }
}

#[test]
fn freedom_analysis_gives_kinds_once_when_never_initialized() {
    use cw_solver::system::body_kinds::BodyKind;
    let mut s = ConstraintSystem::new();
    for i in 0..5 {
        s.add_body(RigidBody::new(i, 0.0, 0.0, 0.0));
    }
    s.set_grounded(0, true).unwrap();
    s.add_constraint(on_line(1, 2, (1.0, 0.0))).unwrap();
    s.add_constraint(on_line(1, 3, (0.0, 1.0))).unwrap();
    s.add_constraint(dist(1.0)).unwrap();
    // Neither a solve nor a least-motion solve gives kinds.
    s.solve().unwrap();
    assert_eq!(s.body_kind(1), BodyKind::None);
    s.body_freedom_report(false).unwrap();
    assert_eq!(s.body_kind(1), BodyKind::Point);
    assert_eq!(s.body_kind(2), BodyKind::Line);
    assert_eq!(s.body_kind(3), BodyKind::Line);
    assert_eq!(s.body_kind(4), BodyKind::None);
    // A body added later has no kind until the next initialize.
    s.add_body(RigidBody::new(5, 0.0, 0.0, 0.0));
    s.add_constraint(on_line(5, 2, (1.0, 0.0))).unwrap();
    s.body_freedom_report(false).unwrap();
    assert_eq!(s.body_kind(5), BodyKind::None);
    s.initialize();
    assert_eq!(s.body_kind(5), BodyKind::Point);
}
