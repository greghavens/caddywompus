//! Inner (hole) loops of a planar face: role, winding, containment and
//! simplicity. A loop's role comes from its winding about the face normal:
//! anticlockwise is the outer loop, clockwise a hole. A hole wound like the
//! outer loop is a second outer loop and the face is rejected.

mod common;

use common::{p3, plate_with_hole};
use cw_math::Point3;
use cw_topology::{FaceLoopProblem, LoopType, TopologyError, loops, validity};

/// A closed polygon through `points`, as the segments `plate_with_hole`
/// takes.
fn ring(points: &[Point3]) -> Vec<[Point3; 2]> {
    (0..points.len())
        .map(|i| [points[i], points[(i + 1) % points.len()]])
        .collect()
}

/// A clockwise unit square at (1,1) inside the 4 x 4 plate.
fn clockwise_inside() -> Vec<[Point3; 2]> {
    ring(&[
        p3(1.0, 1.0, 0.0),
        p3(1.0, 2.0, 0.0),
        p3(2.0, 2.0, 0.0),
        p3(2.0, 1.0, 0.0),
    ])
}

/// The same square wound anticlockwise, like the outer loop.
fn anticlockwise_inside() -> Vec<[Point3; 2]> {
    ring(&[
        p3(1.0, 1.0, 0.0),
        p3(2.0, 1.0, 0.0),
        p3(2.0, 2.0, 0.0),
        p3(1.0, 2.0, 0.0),
    ])
}

fn face_loop_error(problem: FaceLoopProblem) -> TopologyError {
    TopologyError::FaceLoopError { face: 0, problem }
}

#[test]
fn clockwise_hole_inside_is_valid() {
    let (topo, outer, inner) = plate_with_hole(&clockwise_inside());
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(loops::loop_type(&topo, outer), LoopType::Outer);
    assert_eq!(loops::loop_type(&topo, inner), LoopType::Hole);
    assert!(loops::loop_is_outer(&topo, outer));
    assert!(!loops::loop_is_outer(&topo, inner));
}

#[test]
fn hole_wound_like_the_outer_loop_is_a_second_outer_loop() {
    let (topo, _, inner) = plate_with_hole(&anticlockwise_inside());
    assert_eq!(loops::loop_type(&topo, inner), LoopType::Outer);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&face_loop_error(FaceLoopProblem::TooManyOuterLoops)),
        "{problems:?}"
    );
}

#[test]
fn loop_role_comes_from_winding_not_list_position() {
    // The clockwise hole is listed first and the anticlockwise outer loop
    // second: the roles still follow the winding.
    let (mut topo, outer, inner) = plate_with_hole(&clockwise_inside());
    let face = cw_topology::FaceId::new(0);
    let parts = topo.parts_mut();
    parts.faces[face.index() as usize].loops = vec![inner, outer];
    topo.rebuild_index();
    assert_eq!(topo.face_loops(face), &[inner, outer]);
    assert!(loops::loop_is_outer(&topo, outer));
    assert!(!loops::loop_is_outer(&topo, inner));
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn reversing_the_face_swaps_outer_and_hole() {
    // The same loops on a reversed face: the winding is read about the
    // face's normal, so the anticlockwise square becomes a hole and the
    // clockwise one the outer loop.
    let (mut topo, outer, inner) = plate_with_hole(&clockwise_inside());
    topo.set_face_reversed(cw_topology::FaceId::new(0), true)
        .unwrap();
    assert!(
        topo.face(cw_topology::FaceId::new(0))
            .unwrap()
            .is_param_reversed()
    );
    assert_eq!(loops::loop_type(&topo, outer), LoopType::Hole);
    assert_eq!(loops::loop_type(&topo, inner), LoopType::Outer);
}

/// A circular hole approximated by chord segments: four chords of a unit
/// circle centred in the plate, wound clockwise. It stays inside the face.
#[test]
fn chord_circle_hole_stays_inside_face() {
    let hole = ring(&[
        p3(3.0, 2.0, 0.0),
        p3(2.0, 1.0, 0.0),
        p3(1.0, 2.0, 0.0),
        p3(2.0, 3.0, 0.0),
    ]);
    let (topo, _, inner) = plate_with_hole(&hole);
    let problems = validity::check(&topo);
    assert!(
        problems.is_empty(),
        "planar face with a chord-approximated circular hole must be valid: {problems:?}"
    );
    assert_eq!(loops::loop_type(&topo, inner), LoopType::Hole);
}

#[test]
fn hole_outside_the_outer_loop_is_rejected() {
    let outside = ring(&[
        p3(5.0, 5.0, 0.0),
        p3(5.0, 6.0, 0.0),
        p3(6.0, 6.0, 0.0),
        p3(6.0, 5.0, 0.0),
    ]);
    let (topo, outer, inner) = plate_with_hole(&outside);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&face_loop_error(FaceLoopProblem::HoleOutsideOuter)),
        "{problems:?}"
    );
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: inner.index(),
            outer: outer.index(),
        }),
        "{problems:?}"
    );
}

#[test]
fn hole_straddling_the_outer_boundary_is_rejected() {
    // a clockwise hole whose segments cross the outer square
    let straddling = ring(&[
        p3(3.0, 3.0, 0.0),
        p3(3.0, 5.0, 0.0),
        p3(5.0, 5.0, 0.0),
        p3(5.0, 3.0, 0.0),
    ]);
    let (topo, outer, inner) = plate_with_hole(&straddling);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: inner.index(),
            outer: outer.index(),
        }),
        "{problems:?}"
    );
}

#[test]
fn hole_vertex_on_an_outer_edge_is_rejected() {
    // a clockwise triangle whose vertex (2,0), a vertex of its own, lies on
    // the outer bottom edge (0,0)-(4,0)
    let (topo, _, _) = plate_with_hole(&ring(&[
        p3(2.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(3.0, 1.0, 0.0),
    ]));
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::VertexOnEdge { vertex: 4, edge: 0 }),
        "{problems:?}"
    );
}

#[test]
fn hole_sharing_a_segment_with_the_outer_loop_is_rejected() {
    // a clockwise square whose bottom side runs along the outer bottom
    // edge: both of its bottom vertices lie on that edge
    let (topo, _, _) = plate_with_hole(&ring(&[
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(3.0, 1.0, 0.0),
        p3(3.0, 0.0, 0.0),
    ]));
    let problems = validity::check(&topo);
    for vertex in [4, 7] {
        assert!(
            problems.contains(&TopologyError::VertexOnEdge { vertex, edge: 0 }),
            "{problems:?}"
        );
    }
}

#[test]
fn hole_passing_close_to_an_outer_edge_is_valid() {
    // the triangle's vertex sits two resolutions above the bottom edge
    let gap = 2.0 * validity::RESOLUTION;
    let (topo, _, _) = plate_with_hole(&ring(&[
        p3(2.0, gap, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(3.0, 1.0, 0.0),
    ]));
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn coedge_opposition_is_the_reverse_of_its_direction() {
    let (topo, outer, _) = plate_with_hole(&clockwise_inside());
    for &id in topo.loop_coedges(outer) {
        let coedge = topo.coedge(id).unwrap();
        assert!(coedge.forward);
        assert!(!coedge.is_opposed_to_edge());
    }
    let (topo, _, uses) = common::half_plane_fan(&[(0.0, true), (1.0, false)]);
    let reversed = topo.coedge(uses[1]).unwrap();
    assert!(!reversed.forward);
    assert!(reversed.is_opposed_to_edge());
}
