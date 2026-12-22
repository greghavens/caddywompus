//! Rejection of structurally invalid topologies: dangling references,
//! non-manifold edges, broken chaining, orientation, closed-shell rules and
//! the B-Rep body definition outcome codes 33, 41 and 43.

mod common;

use common::{build_box, line, p3, parts_from, unit_circle, unit_z_plane, v3};
use cw_geom::{Arc3D, Circle3D, Curve3D, InfiniteLine3D, NurbsCurve3};
use cw_math::eval::CurveEvaluator;
use cw_topology::{
    BodyId, CoEdge, CoEdgeId, EdgeId, EntityKind, Face, FaceId, Loop, LoopId, ShellId, Topology,
    TopologyError, TopologyParts, VertexId, repair, validity,
};

#[test]
fn constructor_rejects_missing_references() {
    let mut topo = Topology::new();
    // an edge needs its two vertices to exist
    assert_eq!(
        topo.add_edge(
            line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)),
            VertexId::new(0),
            VertexId::new(0)
        )
        .err(),
        Some(TopologyError::MissingReference {
            kind: EntityKind::Vertex,
            index: 0
        })
    );
    let v = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let e = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v, v)
        .unwrap();
    // a co-edge needs its loop to exist
    assert_eq!(
        topo.add_coedge(e, LoopId::new(0), true).err(),
        Some(TopologyError::MissingReference {
            kind: EntityKind::Loop,
            index: 0
        })
    );
    // a face needs its shell to exist
    assert_eq!(
        topo.add_face(unit_z_plane(), ShellId::new(0)).err(),
        Some(TopologyError::MissingReference {
            kind: EntityKind::Shell,
            index: 0
        })
    );
}

#[test]
fn dangling_references_are_reported() {
    // from_parts skips validation: a co-edge with a missing edge, a loop with
    // a missing face and a face with a missing shell all survive into the
    // topology and are reported by check. The loop's dangling face reference
    // and the face's dangling shell reference are additionally reported with
    // both the referring entity and the bad reference — the shell one even
    // though the shell arena is empty — and the co-edge's dangling edge
    // reference, which sits outside the hierarchy, is named the same way.
    let parts = TopologyParts {
        coedges: vec![CoEdge::in_loop_of(EdgeId::new(9), LoopId::new(0), true)],
        loops: vec![Loop {
            face: FaceId::new(9),
            coedges: vec![CoEdgeId::new(0)],
        }],
        faces: vec![Face {
            surface: unit_z_plane(),
            shell: ShellId::new(9),
            loops: vec![LoopId::new(0)],
            reversed: false,
            double_sided: true,
        }],
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    let problems = validity::check(&topo);
    let coedge_problems: Vec<_> = problems
        .iter()
        .filter(|p| matches!(p, TopologyError::BrokenCoedgeStructure { .. }))
        .collect();
    assert_eq!(coedge_problems.len(), 3, "{problems:?}");
    assert!(
        coedge_problems
            .iter()
            .all(|p| *p == &TopologyError::BrokenCoedgeStructure { index: 0 })
    );
    assert!(
        problems.iter().any(|p| {
            *p == TopologyError::DanglingReference {
                entity: "loop 0".into(),
                reference: "face 9".into(),
            }
        }),
        "{problems:?}"
    );
    // The co-edge's dangling edge reference sits outside the hierarchy, so
    // it is named with both the referring entity and the bad reference.
    assert!(
        problems.iter().any(|p| {
            *p == TopologyError::DanglingReference {
                entity: "co-edge 0".into(),
                reference: "edge 9".into(),
            }
        }),
        "{problems:?}"
    );
    // The face's dangling shell reference is a hierarchy reference and is
    // reported even though the shell arena is empty: the reverse pass is
    // independent of the parents.
    assert!(
        problems.iter().any(|p| {
            *p == TopologyError::DanglingReference {
                entity: "face 0".into(),
                reference: "shell 9".into(),
            }
        }),
        "{problems:?}"
    );
}

#[test]
fn cross_shell_edge_does_not_close_either_shell() {
    // Two closed-marked shells using the same edge in opposite directions:
    // each shell must be rejected by its own incidence, and the body must
    // not be solid.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell_a = topo.add_shell(lump, true).unwrap();
    let shell_b = topo.add_shell(lump, true).unwrap();

    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();

    let face_a = topo.add_face(unit_z_plane(), shell_a).unwrap();
    let loop_a = topo.add_loop(face_a).unwrap();
    topo.add_coedge(edge, loop_a, true).unwrap();
    let face_b = topo.add_face(unit_z_plane(), shell_b).unwrap();
    let loop_b = topo.add_loop(face_b).unwrap();
    topo.add_coedge(edge, loop_b, false).unwrap();

    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::ClosedShellWithBoundary {
            index: shell_a.index()
        }),
        "{problems:?}"
    );
    assert!(
        problems.contains(&TopologyError::ClosedShellWithBoundary {
            index: shell_b.index()
        }),
        "{problems:?}"
    );
    assert!(
        !topo.is_solid(body).unwrap(),
        "a body whose shells are only closed by each other's co-edges is not solid"
    );
}

#[test]
fn open_curve_with_one_vertex_does_not_close_a_shell() {
    // A line with one shared vertex on a plane, one use in one loop, shell
    // marked closed: the edge has a curve, so it is no degenerate edge — its
    // far end disagrees with the vertex (outcome code 37), and its single
    // use is a boundary that keeps the shell open. is_solid must not
    // certify the body.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let v = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v, v)
        .unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::EdgeGeometryMismatch {
            index: edge.index()
        }),
        "{problems:?}"
    );
    assert!(
        !validity::shell_is_closed(&topo, shell.index() as usize),
        "a single use of a curved edge must not close the shell, got {problems:?}"
    );
    assert!(
        !topo.is_solid(body).unwrap(),
        "is_solid must not certify an open shell"
    );
}

#[test]
fn dangling_coedges_do_not_reach_an_empty_closure_tally() {
    // A closed shell whose only loop lists a dangling co-edge id: the
    // unresolvable use makes the closure claim unsound, so the shell must
    // not tally as closed through an empty incidence map.
    let parts = parts_from(
        &[],                             // no vertices
        &[],                             // no edges
        &[],                             // no co-edges
        &[(0, vec![5])],                 // loop 0 lists co-edge 5, which is missing
        &[(0, unit_z_plane(), vec![0])], // face 0 → shell 0
        &[(vec![0], 0, true)],           // shell 0 lists face 0, marked closed
        &[(vec![0], 0)],                 // lump 0 lists shell 0
        &[vec![0]],                      // body 0 lists lump 0
    );
    let topo = Topology::from_parts(parts);
    assert!(
        !validity::shell_is_closed(&topo, 0),
        "dangling co-edges must not close a shell"
    );
    assert!(!topo.is_solid(BodyId::new(0)).unwrap());
}

#[test]
fn borrowed_faces_do_not_close_a_shell() {
    // Review audit: reciprocal shell ownership lacked direct coverage. The
    // closure walk counts a face only when it reciprocally belongs to the
    // shell: shell 0 lists the face, but the face names shell 1, so the
    // borrowed face contributes nothing to shell 0's tally and shell 0 does
    // not close, while the owner shell does. (The hierarchy check reports
    // the mismatched listing separately.)
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let borrower = topo.add_shell(lump, true).unwrap();
    let owner = topo.add_shell(lump, false).unwrap();

    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let face = topo.add_face(unit_z_plane(), owner).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    topo.add_coedge(edge, loop_id, false).unwrap();

    // The borrower lists a face it does not own through the mutable parts.
    topo.parts_mut().shells[borrower.index() as usize]
        .faces
        .push(face);

    assert!(
        !validity::shell_is_closed(&topo, borrower.index() as usize),
        "a shell must not tally another shell's face towards its closure"
    );
    assert!(
        validity::shell_is_closed(&topo, owner.index() as usize),
        "the owner shell's own faces must still close it"
    );
}

#[test]
fn empty_closed_shell_is_rejected() {
    // An empty closed-marked shell bounds no volume.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::ClosedShellWithBoundary {
            index: shell.index()
        }),
        "{problems:?}"
    );
    assert!(!topo.is_solid(body).unwrap());
}

#[test]
fn disconnected_closed_shell_is_rejected() {
    // Two components, each closed by its own doubled edge, sharing no edge:
    // the shell is closed but not one connected sheet.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();

    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e1 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e2 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();

    let face1 = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop1 = topo.add_loop(face1).unwrap();
    topo.add_coedge(e1, loop1, true).unwrap();
    topo.add_coedge(e1, loop1, false).unwrap();
    let face2 = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop2 = topo.add_loop(face2).unwrap();
    topo.add_coedge(e2, loop2, true).unwrap();
    topo.add_coedge(e2, loop2, false).unwrap();

    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::ShellNotConnected {
            index: shell.index()
        }),
        "{problems:?}"
    );
    assert!(
        !topo.is_solid(body).unwrap(),
        "a disconnected shell is not a solid boundary"
    );
}

#[test]
fn hierarchy_references_are_checked_in_both_directions() {
    // Stored parts with: edge endpoints missing (no vertices at all), a loop
    // listing a nonexistent co-edge, a face listing its loop twice, a face
    // whose shell does not list it, and dangling hierarchy references
    // (lump → body, shell → lump).
    let parts = parts_from(
        &[],                                           // no vertices
        &[line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0))], // edge 0: endpoints dangle
        &[],                                           // no co-edges
        &[(9, vec![5])], // loop 0 → face 9 (dangles), co-edge 5 (missing)
        &[(0, unit_z_plane(), vec![0, 0])], // face 0 → shell 0, loop 0 listed twice
        &[(vec![], 9, false)], // shell 0 → lump 9 (dangles), lists no faces
        &[(vec![0], 9)], // lump 0 → body 9 (dangles), lists shell 0
        &[vec![]],       // body 0 lists no lumps
    );
    let topo = Topology::from_parts(parts);
    let problems = validity::check(&topo);

    let has = |entity: &str, reference: &str| {
        problems.iter().any(|p| {
            matches!(
                p,
                TopologyError::DanglingReference { entity: e, reference: r }
                if e == entity && r == reference
            ) || matches!(
                p,
                TopologyError::HierarchyMismatch { entity: e2, reference: r2 }
                if e2 == entity && r2 == reference
            )
        })
    };
    // edge endpoints
    assert!(has("edge 0", "start vertex 0"), "{problems:?}");
    assert!(has("edge 0", "end vertex 0"), "{problems:?}");
    // a loop listing only a nonexistent co-edge
    assert!(has("loop 0", "co-edge 5"), "{problems:?}");
    // duplicate children
    assert!(has("face 0", "loop 0 listed twice"), "{problems:?}");
    // a child whose declared parent does not list it
    assert!(has("face 0", "not listed under shell 0"), "{problems:?}");
    // dangling hierarchy references, reported with referrer and reference
    assert!(has("lump 0", "body 9"), "{problems:?}");
    assert!(has("shell 0", "lump 9"), "{problems:?}");
    assert!(has("loop 0", "face 9"), "{problems:?}");
}

#[test]
fn a_dangling_parent_is_reported_once_per_orphan_child() {
    // M4: the reverse direction must not multiply work per parent. Two
    // bodies each scan the child arena; an orphaned lump naming a dangling
    // body is reported once for the level, not once per parent.
    let parts = parts_from(
        &[],               // no vertices
        &[],               // no edges
        &[],               // no co-edges
        &[],               // no loops
        &[],               // no faces
        &[],               // no shells
        &[(vec![], 5)],    // lump 0 → body 5 (dangles), lists no shells
        &[vec![], vec![]], // two bodies, each listing no lumps
    );
    let topo = Topology::from_parts(parts);
    let problems = validity::check(&topo);
    let dangling: Vec<_> = problems
        .iter()
        .filter(|p| {
            matches!(
                p,
                TopologyError::DanglingReference { entity, reference }
                    if entity == "lump 0" && reference == "body 5"
            )
        })
        .collect();
    assert_eq!(dangling.len(), 1, "{problems:?}");
}

#[test]
fn non_manifold_edge_needs_alternating_uses() {
    // Three single-sided faces around one edge: an edge may have more than
    // two uses, but around it the uses must alternate in direction, which
    // an odd count cannot do. The body is not manifold.
    let (topo, edge, _) = common::half_plane_fan(&[(0.0, true), (2.0, false), (4.0, true)]);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::MisorientedFaces {
            index: edge.index()
        }),
        "{problems:?}"
    );
    assert!(!topo.is_manifold());
}

#[test]
fn broken_loop_chaining_is_rejected() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(5.0, 5.0, 0.0));
    let v3 = topo.add_vertex(p3(6.0, 5.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(5.0, 5.0, 0.0), p3(6.0, 5.0, 0.0)), v2, v3)
        .unwrap();
    topo.add_coedge(e0, loop_id, true).unwrap();
    topo.add_coedge(e1, loop_id, true).unwrap();
    // the second co-edge starts where the first did not end
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::BrokenCoedgeStructure {
            index: loop_id.index()
        }]
    );
}

#[test]
fn same_direction_on_a_closed_shell_is_rejected() {
    // two faces sharing an edge, both co-edges running the edge forward, in a
    // closed shell: inconsistent orientation
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(0.0, 1.0, 0.0));
    let shared = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e_ab = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)), v1, v2)
        .unwrap();
    let e_ba = topo
        .add_edge(line(p3(0.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), v2, v0)
        .unwrap();
    let e_cb = topo
        .add_edge(line(p3(0.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), v2, v0)
        .unwrap();

    let face_a = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_a = topo.add_loop(face_a).unwrap();
    topo.add_coedge(shared, loop_a, true).unwrap();
    topo.add_coedge(e_ab, loop_a, true).unwrap();
    topo.add_coedge(e_ba, loop_a, true).unwrap();

    let face_b = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_b = topo.add_loop(face_b).unwrap();
    topo.add_coedge(shared, loop_b, true).unwrap();
    topo.add_coedge(e_ab, loop_b, true).unwrap();
    topo.add_coedge(e_cb, loop_b, true).unwrap();

    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::MisorientedFaces {
            index: shared.index()
        }),
        "{problems:?}"
    );
    // the two private edges are boundary edges of a closed shell
    assert!(
        problems.contains(&TopologyError::ClosedShellWithBoundary {
            index: shell.index()
        }),
        "{problems:?}"
    );
}

#[test]
fn closed_shell_with_boundary_edge_is_rejected() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo.add_edge(unit_circle(), v, v).unwrap();
    topo.add_coedge(e, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::ClosedShellWithBoundary {
            index: shell.index()
        }]
    );
}

#[test]
fn face_without_loops_is_outcome_code_33() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::FaceWithoutLoops {
            index: face.index()
        }]
    );
    assert!(
        problems[0]
            .spec_identifier()
            .is_some_and(|id| id.contains("33"))
    );
}

#[test]
fn repeated_edge_on_a_face_is_outcome_code_41() {
    // one face with two loops sharing a single edge
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let inner = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo.add_edge(unit_circle(), v, v).unwrap();
    topo.add_coedge(e, outer, true).unwrap();
    topo.add_coedge(e, inner, true).unwrap();
    let problems = validity::check(&topo);
    // the two loops are the same anticlockwise circle: besides the repeat,
    // both are outer loops and they share the circle's vertex
    assert_eq!(
        problems,
        vec![
            TopologyError::RepeatedEdgeOnFace {
                face: face.index(),
                edge: e.index()
            },
            TopologyError::FaceLoopError {
                face: face.index(),
                problem: cw_topology::FaceLoopProblem::TooManyOuterLoops,
            },
            TopologyError::FaceLoopError {
                face: face.index(),
                problem: cw_topology::FaceLoopProblem::SharedVertex,
            },
        ]
    );
    assert!(
        problems[0]
            .spec_identifier()
            .is_some_and(|id| id.contains("41"))
    );
}

#[test]
fn loop_without_edges_is_outcome_code_43() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::LoopWithoutEdges {
            index: loop_id.index()
        }]
    );
    assert!(
        problems[0]
            .spec_identifier()
            .is_some_and(|id| id.contains("43"))
    );
}

#[test]
fn broken_vertex_fan_is_detected() {
    // Two triangular faces meeting only at vertex v: they share no edge, so
    // the co-edges around v form two disconnected fans.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();

    let v = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let a = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(0.0, 1.0, 0.0));
    let c = topo.add_vertex(p3(-1.0, 0.0, 0.0));
    let d = topo.add_vertex(p3(0.0, -1.0, 0.0));

    let face_a = topo.add_face(unit_z_plane(), shell).unwrap();
    let face_b = topo.add_face(unit_z_plane(), shell).unwrap();

    let e_va = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v, a)
        .unwrap();
    let e_ab = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)), a, b)
        .unwrap();
    let e_bv = topo
        .add_edge(line(p3(0.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), b, v)
        .unwrap();
    let e_vc = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(-1.0, 0.0, 0.0)), v, c)
        .unwrap();
    let e_cd = topo
        .add_edge(line(p3(-1.0, 0.0, 0.0), p3(0.0, -1.0, 0.0)), c, d)
        .unwrap();
    let e_dv = topo
        .add_edge(line(p3(0.0, -1.0, 0.0), p3(0.0, 0.0, 0.0)), d, v)
        .unwrap();

    let loop_a = topo.add_loop(face_a).unwrap();
    topo.add_coedge(e_va, loop_a, true).unwrap();
    topo.add_coedge(e_ab, loop_a, true).unwrap();
    topo.add_coedge(e_bv, loop_a, true).unwrap();
    let loop_b = topo.add_loop(face_b).unwrap();
    topo.add_coedge(e_vc, loop_b, true).unwrap();
    topo.add_coedge(e_cd, loop_b, true).unwrap();
    topo.add_coedge(e_dv, loop_b, true).unwrap();

    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::BrokenVertexFan { index: v.index() }),
        "{problems:?}"
    );
    // the other corners are ordinary boundary vertices
    for other in [a, b, c, d] {
        assert!(
            validity::vertex_fan_is_manifold(&topo, other.index() as usize),
            "vertex {} should be manifold",
            other.index()
        );
    }
}

#[test]
fn box_corner_is_manifold() {
    // every box corner is a single fan, so no vertex is reported non-manifold
    let topo = build_box().topo;
    let problems = validity::check(&topo);
    assert!(
        !problems
            .iter()
            .any(|p| matches!(p, TopologyError::BrokenVertexFan { .. })),
        "{problems:?}"
    );
    for index in 0..topo.parts().vertices.len() {
        assert!(
            validity::vertex_fan_is_manifold(&topo, index),
            "vertex {index} should be manifold"
        );
    }
}

#[test]
fn bowtie_loop_is_self_intersecting() {
    // A planar face whose outer loop crosses itself: the segments
    // (2,0)-(0,2) and (2,2)-(0,0) intersect at (1,1).
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let a = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let c = topo.add_vertex(p3(0.0, 2.0, 0.0));
    let d = topo.add_vertex(p3(2.0, 2.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), a, b)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(2.0, 0.0, 0.0), p3(0.0, 2.0, 0.0)), b, c)
        .unwrap();
    let e2 = topo
        .add_edge(line(p3(0.0, 2.0, 0.0), p3(2.0, 2.0, 0.0)), c, d)
        .unwrap();
    let e3 = topo
        .add_edge(line(p3(2.0, 2.0, 0.0), p3(0.0, 0.0, 0.0)), d, a)
        .unwrap();
    topo.add_coedge(e0, loop_id, true).unwrap();
    topo.add_coedge(e1, loop_id, true).unwrap();
    topo.add_coedge(e2, loop_id, true).unwrap();
    topo.add_coedge(e3, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::SelfIntersectingLoop {
            index: loop_id.index()
        }]
    );
}

#[test]
fn circular_hole_inside_square_is_problem_free() {
    // A full-circle co-edge as a hole of a square face: the curved edge is
    // tessellated, so the hole is a real 32-gon that lies strictly inside
    // the outer square, wound opposite to it. Before the tessellation the
    // circle projected to a single point and the planar checks were skipped
    // as degenerate.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let hole = topo.add_loop(face).unwrap();
    // The outer square, counter-clockwise seen from +z.
    let s0 = topo.add_vertex(p3(-2.0, -2.0, 0.0));
    let s1 = topo.add_vertex(p3(2.0, -2.0, 0.0));
    let s2 = topo.add_vertex(p3(2.0, 2.0, 0.0));
    let s3 = topo.add_vertex(p3(-2.0, 2.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(-2.0, -2.0, 0.0), p3(2.0, -2.0, 0.0)), s0, s1)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(2.0, -2.0, 0.0), p3(2.0, 2.0, 0.0)), s1, s2)
        .unwrap();
    let e2 = topo
        .add_edge(line(p3(2.0, 2.0, 0.0), p3(-2.0, 2.0, 0.0)), s2, s3)
        .unwrap();
    let e3 = topo
        .add_edge(line(p3(-2.0, 2.0, 0.0), p3(-2.0, -2.0, 0.0)), s3, s0)
        .unwrap();
    topo.add_coedge(e0, outer, true).unwrap();
    topo.add_coedge(e1, outer, true).unwrap();
    topo.add_coedge(e2, outer, true).unwrap();
    topo.add_coedge(e3, outer, true).unwrap();
    // The hole: one backward co-edge on a unit circle, wound clockwise.
    let hv = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
    );
    let he = topo.add_edge(circle, hv, hv).unwrap();
    topo.add_coedge(he, hole, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn overlapping_holes_are_reported() {
    // Two circular holes of one planar face whose discs overlap: holes must
    // be disjoint. Both are strictly inside the outer square and wound
    // opposite to it, so the only problem is the hole-hole intersection.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let hole_a = topo.add_loop(face).unwrap();
    let hole_b = topo.add_loop(face).unwrap();
    // The outer square ±3, counter-clockwise seen from +z.
    let corners = [
        p3(-3.0, -3.0, 0.0),
        p3(3.0, -3.0, 0.0),
        p3(3.0, 3.0, 0.0),
        p3(-3.0, 3.0, 0.0),
    ];
    let mut prev = topo.add_vertex(corners[0]);
    let first = prev;
    let mut edge_ids = Vec::new();
    for i in 1..4 {
        let next = topo.add_vertex(corners[i]);
        let e = topo
            .add_edge(line(corners[i - 1], corners[i]), prev, next)
            .unwrap();
        edge_ids.push(e);
        prev = next;
    }
    let closing = topo
        .add_edge(line(corners[3], corners[0]), prev, first)
        .unwrap();
    edge_ids.push(closing);
    for e in edge_ids {
        topo.add_coedge(e, outer, true).unwrap();
    }
    // Two unit circles centred at (+-0.75, 0): they overlap, each lies
    // strictly inside the square. Both wound clockwise (backward co-edges).
    for cx in [0.75, -0.75] {
        let hv = topo.add_vertex(p3(cx + 1.0, 0.0, 0.0));
        let circle = Curve3D::Circle(
            Circle3D::create_by_center(p3(cx, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
        );
        let e = topo.add_edge(circle, hv, hv).unwrap();
        let loop_id = if cx > 0.0 { hole_a } else { hole_b };
        topo.add_coedge(e, loop_id, false).unwrap();
    }
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![
            TopologyError::FaceLoopError {
                face: face.index(),
                problem: cw_topology::FaceLoopProblem::HolesNotDisjoint,
            },
            TopologyError::HolesIntersecting {
                first: hole_a.index(),
                second: hole_b.index(),
            }
        ]
    );
}

#[test]
fn tessellation_refines_to_catch_a_near_tangent_hole() {
    // A unit circular hole in a square of half-width 0.997 whose outward
    // normals sit halfway between the directions of a fixed 32-sample
    // tessellation (the seam is at angle 0, so samples run at multiples of
    // 11.25 deg and the normals at 5.625 deg + k*90 deg). Every fixed-
    // resolution sample projects to at most cos(pi/32) ~= 0.99518 and stays
    // inside, while the true circle reaches 1.0 and crosses all four sides.
    // The error-bounded tessellation must refine near the ambiguous
    // separations and report the hole outside the outer loop.
    let half = 0.997;
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let hole = topo.add_loop(face).unwrap();
    // The square: corners at the intersections of adjacent half-planes with
    // normals 5.625 deg + k*90 deg, i.e. at radius half*sqrt(2) and angle
    // 50.625 deg + k*90 deg, counter-clockwise seen from +z.
    let corner_r = half * std::f64::consts::SQRT_2;
    let mut corners = Vec::new();
    let mut verts = Vec::new();
    for k in 0..4u32 {
        let ang = (50.625 + 90.0 * f64::from(k)).to_radians();
        let corner = p3(corner_r * ang.cos(), corner_r * ang.sin(), 0.0);
        let v = topo.add_vertex(corner);
        corners.push(corner);
        verts.push(v);
    }
    for i in 0..4usize {
        let j = (i + 1) % 4;
        let e = topo
            .add_edge(line(corners[i], corners[j]), verts[i], verts[j])
            .unwrap();
        topo.add_coedge(e, outer, true).unwrap();
    }
    // The hole: one backward co-edge on a unit circle with its seam at
    // (1, 0, 0), wound clockwise.
    let hv = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
    );
    let he = topo.add_edge(circle, hv, hv).unwrap();
    topo.add_coedge(he, hole, false).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: hole.index(),
            outer: outer.index(),
        }),
        "the near-tangent hole crosses the square: {problems:?}"
    );
}

#[test]
fn inner_simplicity_is_checked_without_an_outer_area() {
    // A face whose outer loop projects to zero area (two co-edges on one
    // degenerate edge: the loop is a single point) must not skip the
    // inner loops' simplicity check — a bowtie hole is still a bowtie.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let inner = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let de = topo.add_degenerate_edge(v).unwrap();
    topo.add_coedge(de, outer, true).unwrap();
    topo.add_coedge(de, outer, false).unwrap();
    // The inner loop: the bowtie from the self-intersection fixture.
    let a = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let c = topo.add_vertex(p3(0.0, 2.0, 0.0));
    let d = topo.add_vertex(p3(2.0, 2.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), a, b)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(2.0, 0.0, 0.0), p3(0.0, 2.0, 0.0)), b, c)
        .unwrap();
    let e2 = topo
        .add_edge(line(p3(0.0, 2.0, 0.0), p3(2.0, 2.0, 0.0)), c, d)
        .unwrap();
    let e3 = topo
        .add_edge(line(p3(2.0, 2.0, 0.0), p3(0.0, 0.0, 0.0)), d, a)
        .unwrap();
    topo.add_coedge(e0, inner, true).unwrap();
    topo.add_coedge(e1, inner, true).unwrap();
    topo.add_coedge(e2, inner, true).unwrap();
    topo.add_coedge(e3, inner, true).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::SelfIntersectingLoop {
            index: inner.index()
        }),
        "inner simplicity must not depend on the outer projection: {problems:?}"
    );
}

#[test]
fn hole_overlap_is_checked_without_an_outer_area() {
    // The same zero-area outer projection must not skip the hole-hole pass:
    // two overlapping circular holes are reported even when the outer loop
    // is degenerate.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let hole_a = topo.add_loop(face).unwrap();
    let hole_b = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let de = topo.add_degenerate_edge(v).unwrap();
    topo.add_coedge(de, outer, true).unwrap();
    topo.add_coedge(de, outer, false).unwrap();
    // Two unit circles centred at (+-0.75, 0): their discs overlap.
    for cx in [0.75, -0.75] {
        let hv = topo.add_vertex(p3(cx + 1.0, 0.0, 0.0));
        let circle = Curve3D::Circle(
            Circle3D::create_by_center(p3(cx, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
        );
        let e = topo.add_edge(circle, hv, hv).unwrap();
        let loop_id = if cx > 0.0 { hole_a } else { hole_b };
        topo.add_coedge(e, loop_id, false).unwrap();
    }
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::HolesIntersecting {
            first: hole_a.index(),
            second: hole_b.index(),
        }),
        "hole-hole overlap must not depend on the outer projection: {problems:?}"
    );
}

#[test]
fn infinite_line_edge_is_rejected() {
    // an infinite line is unbounded curve geometry: valid edge curves are
    // arc, circle, ellipse, elliptical arc, line and NURBS (the body
    // definition rejects InfiniteLine3D), so the edge fails agreement
    let mut topo = Topology::new();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let infinite = Curve3D::InfiniteLine(
        InfiniteLine3D::create(p3(0.0, 0.0, 0.0), v3(1.0, 0.0, 0.0)).unwrap(),
    );
    let e = topo.add_edge(infinite, v0, v1).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::EdgeGeometryMismatch { index: e.index() }]
    );
    assert!(
        problems[0]
            .spec_identifier()
            .is_some_and(|id| id.contains("37"))
    );
}

#[test]
fn edge_endpoints_must_match_vertices() {
    // the curve runs from (0,0,0) to (2,0,0): the high end disagrees with v1,
    // so the edge fails the curve-versus-vertex agreement check (outcome 37)
    let mut topo = Topology::new();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::EdgeGeometryMismatch { index: e.index() }]
    );
}

#[test]
fn closed_circle_edge_is_accepted() {
    // a full circle carries the same vertex at both ends: a closed edge, not
    // a collapsed pole, and the curve agrees with the vertex
    let mut topo = Topology::new();
    let hv = topo.add_vertex(p3(1.0, 0.0, 0.0));
    topo.add_edge(unit_circle(), hv, hv).unwrap();
    let problems = validity::check(&topo);
    assert!(
        !problems
            .iter()
            .any(|p| matches!(p, TopologyError::EdgeGeometryMismatch { .. })),
        "closed circle edge must be accepted: {problems:?}"
    );
}

#[test]
fn non_finite_vertex_fails_endpoint_agreement() {
    // a finite line with a NaN vertex: NaN > tol_sq is false, so the old
    // distance comparison passed vacuously. The agreement check must reject
    // non-finite data instead of failing open.
    let mut topo = Topology::new();
    let v0 = topo.add_vertex(p3(f64::NAN, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::EdgeGeometryMismatch { index: e.index() }),
        "{problems:?}"
    );
}

#[test]
fn closed_curve_with_distinct_end_ids_is_rejected() {
    // a closed curve carries ONE shared vertex at both ends: two distinct
    // ids at the same correct point satisfy the distance checks but do not
    // establish closure, so the edge fails outcome code 37.
    let mut topo = Topology::new();
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0)); // coincident, distinct id
    let e = topo.add_edge(unit_circle(), v0, v1).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::EdgeGeometryMismatch { index: e.index() }),
        "{problems:?}"
    );
}

/// A uniform periodic cubic NURBS curve: five control points and five knots,
/// the last point repeating the first, make it closed with period 4 —
/// `is_closed` holds by period, and the range ends evaluate to one point.
fn periodic_nurbs_curve() -> NurbsCurve3 {
    let base = [
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.5),
        p3(-1.0, 0.0, 0.0),
        p3(0.0, -1.0, -0.5),
    ];
    let pts: Vec<_> = (0..5).map(|i| base[i % 4]).collect();
    let knots: Vec<f64> = (0..5).map(f64::from).collect();
    NurbsCurve3::create_non_rational(&pts, 3, &knots, true).unwrap()
}

#[test]
fn closed_nurbs_curve_with_distinct_end_ids_is_rejected() {
    // Review audit: closed NURBS geometry lacked direct coverage. The
    // shared-vertex closure rule is not circle-specific: a periodic NURBS
    // curve is closed geometry too, and two distinct ids at the same
    // evaluated point satisfy the distance checks but do not establish
    // closure, so the edge fails outcome code 37.
    let curve = periodic_nurbs_curve();
    assert!(curve.is_closed());
    let mut topo = Topology::new();
    let start = curve.point_at(curve.parameter_range().start).unwrap();
    let v0 = topo.add_vertex(start);
    let v1 = topo.add_vertex(start); // coincident, distinct id
    let e = topo.add_edge(Curve3D::Nurbs(curve), v0, v1).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::EdgeGeometryMismatch { index: e.index() }),
        "{problems:?}"
    );
}

#[test]
fn closed_nurbs_curve_with_shared_vertex_is_accepted() {
    // The same closed NURBS curve with one shared vertex at both ends:
    // closure by id, the evaluated range ends agree with the vertex, and
    // the edge passes the agreement check — a closed spline edge, not a
    // degenerate edge (outcome code 37 skips only edges without a curve).
    let curve = periodic_nurbs_curve();
    assert!(curve.is_closed());
    let mut topo = Topology::new();
    let start = curve.point_at(curve.parameter_range().start).unwrap();
    let v = topo.add_vertex(start);
    topo.add_edge(Curve3D::Nurbs(curve), v, v).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn open_edge_claiming_closure_is_rejected() {
    // start == end with an open curve: the edge has a curve, so it is not
    // degenerate, and the curve's far end disagrees with the shared vertex
    // (outcome code 37).
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let w0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let e = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), w0, w0)
        .unwrap();
    topo.add_coedge(e, loop_id, true).unwrap();
    assert!(!topo.edge(e).unwrap().is_degenerate());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::EdgeGeometryMismatch { index: e.index() }),
        "open edge with coincident vertices must be rejected: {problems:?}"
    );
}

#[test]
fn repeated_hierarchy_ids_do_not_amplify_face_reports() {
    // review finding 15: traversal and validation must not amplify malformed
    // hierarchy. A duplicated lump under the body (set through parts_mut) is
    // a hierarchy problem, but the face-level checks run over the entity
    // arena, so the shared-edge repetition of the face is reported exactly
    // once — never once per path through the hierarchy.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let inner = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo.add_edge(unit_circle(), v, v).unwrap();
    topo.add_coedge(e, outer, true).unwrap();
    topo.add_coedge(e, inner, true).unwrap();
    // duplicate the lump under the body
    topo.parts_mut().bodies[body.index() as usize]
        .lumps
        .push(lump);
    let problems = validity::check(&topo);
    let repeated = problems
        .iter()
        .filter(|p| matches!(p, TopologyError::RepeatedEdgeOnFace { .. }))
        .count();
    assert_eq!(
        repeated, 1,
        "repeated hierarchy ids amplified the face report: {problems:?}"
    );
}

#[test]
fn semicircle_and_diameter_loop_is_simple() {
    // Review finding (High): a bounded arc contributes both endpoints and the
    // next straight co-edge contributes its start, so the junction appeared
    // twice in a row. The chord before the duplicate and the diameter after
    // it were then compared as non-adjacent touching segments, and the loop
    // was reported self-intersecting. Each topological junction is emitted
    // exactly once now, from the vertex the co-edge starts at; the curve
    // contributes only the interior samples between junctions. Tested in
    // both traversal directions.
    let arc = Curve3D::Arc(
        Arc3D::create_by_center(
            p3(0.0, 0.0, 0.0),
            v3(0.0, 0.0, 1.0),
            v3(1.0, 0.0, 0.0),
            1.0,
            0.0,
            std::f64::consts::PI,
        )
        .unwrap(),
    );
    // The vertices are the evaluated arc endpoints, exactly as the old
    // tessellation saw them, so the duplicated junction is bit-exact.
    let range = arc.parameter_range();
    let start_pt = arc.point_at(range.start).unwrap();
    let end_pt = arc.point_at(range.end).unwrap();

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v_start = topo.add_vertex(start_pt);
    let v_end = topo.add_vertex(end_pt);
    let arc_edge = topo.add_edge(arc, v_start, v_end).unwrap();
    let diameter = topo
        .add_edge(line(end_pt, start_pt), v_end, v_start)
        .unwrap();
    topo.add_coedge(arc_edge, loop_id, true).unwrap();
    topo.add_coedge(diameter, loop_id, true).unwrap();

    let problems = validity::check(&topo);
    assert!(
        problems.is_empty(),
        "semicircle closed by its diameter must be simple: {problems:?}"
    );

    // The same loop reversed: diameter backward, then arc backward. The
    // face is reversed with it, so the loop stays the face's outer loop.
    repair::reverse_loop(&mut topo, loop_id);
    topo.set_face_reversed(face, true).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.is_empty(),
        "reversed semicircle-and-diameter loop must be simple: {problems:?}"
    );
}
