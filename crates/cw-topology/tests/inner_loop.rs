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
    // the face fails the loop rules once; no loop is named
    let (topo, _, _) = plate_with_hole(&outside);
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![face_loop_error(FaceLoopProblem::HoleOutsideOuter)]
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

/// A face on the z = 0 plane in an open shell, one loop per point list, each
/// a closed polygon of straight edges in list order.
fn polygon_face(loops_: &[&[Point3]]) -> (cw_topology::Topology, Vec<cw_topology::LoopId>) {
    let mut topo = cw_topology::Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(common::unit_z_plane(), shell).unwrap();
    let mut ids = Vec::new();
    for points in loops_ {
        let l = topo.add_loop(face).unwrap();
        let vs: Vec<_> = points.iter().map(|&p| topo.add_vertex(p)).collect();
        for i in 0..points.len() {
            let j = (i + 1) % points.len();
            let e = topo
                .add_edge(common::line(points[i], points[j]), vs[i], vs[j])
                .unwrap();
            topo.add_coedge(e, l, true).unwrap();
        }
        ids.push(l);
    }
    (topo, ids)
}

/// The anticlockwise square [0, 10]².
fn big_square() -> [Point3; 4] {
    [
        p3(0.0, 0.0, 0.0),
        p3(10.0, 0.0, 0.0),
        p3(10.0, 10.0, 0.0),
        p3(0.0, 10.0, 0.0),
    ]
}

#[test]
fn containment_tests_a_third_along_a_straight_edge() {
    // A straight edge on a plane is three intervals, so the hole's test
    // point is the middle of its first third, (9.5, 5): inside the square,
    // although the edge's own middle (10.5, 5) is not.
    let hole = [p3(9.0, 5.0, 0.0), p3(12.0, 5.0, 0.0), p3(12.0, 4.0, 0.0)];
    let (topo, ids) = polygon_face(&[&big_square(), &hole]);
    assert_eq!(loops::loop_type(&topo, ids[1]), LoopType::Hole);
    assert!(loops::loop_contains(&topo, ids[0], ids[1]));
}

#[test]
fn a_tiny_circular_hole_is_a_hole() {
    // a clockwise circle of radius 1.5e-6 encloses far less than 1e-11, yet
    // winds once clockwise about its inside
    let (mut topo, ids) = polygon_face(&[&big_square()]);
    let face = topo.loop_(ids[0]).unwrap().face;
    let r = 1.5e-6;
    let circle = cw_geom::Curve3D::Circle(
        cw_geom::Circle3D::create_by_center(p3(5.0, 5.0, 0.0), common::v3(0.0, 0.0, -1.0), r)
            .unwrap(),
    );
    use cw_math::eval::CurveEvaluator;
    let start = circle.point_at(circle.parameter_range().start).unwrap();
    let v = topo.add_vertex(start);
    let e = topo.add_edge(circle, v, v).unwrap();
    let hole = topo.add_loop(face).unwrap();
    topo.add_coedge(e, hole, true).unwrap();
    assert_eq!(loops::loop_type(&topo, hole), LoopType::Hole);
}

#[test]
fn winding_about_the_inside_decides_over_turning() {
    // a clockwise square with two anticlockwise curls on its bottom side:
    // the turning adds up to a full anticlockwise turn, but the loop winds
    // clockwise about the square's inside, so it is a hole
    let points = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 10.0, 0.0),
        p3(10.0, 10.0, 0.0),
        p3(10.0, 0.0, 0.0),
        p3(6.0, 0.0, 0.0),
        p3(4.0, -1.0, 0.0),
        p3(5.0, -2.0, 0.0),
        p3(6.0, -1.0, 0.0),
        p3(4.0, 0.0, 0.0),
        p3(3.0, 0.0, 0.0),
        p3(1.0, -1.0, 0.0),
        p3(2.0, -2.0, 0.0),
        p3(3.0, -1.0, 0.0),
        p3(1.0, 0.0, 0.0),
    ];
    let (topo, ids) = polygon_face(&[&points]);
    assert_eq!(loops::loop_type(&topo, ids[0]), LoopType::Hole);
}

#[test]
fn a_test_point_within_twice_the_resolution_is_inconclusive() {
    // every test point of this sliver hole lies within 2e-6 of the square's
    // right side, so each is inconclusive and the hole counts as contained
    let hole = [
        p3(10.0 + 1e-7, 4.0, 0.0),
        p3(10.0 + 1e-7, 6.0, 0.0),
        p3(10.0 + 5e-7, 5.0, 0.0),
    ];
    let (topo, ids) = polygon_face(&[&big_square(), &hole]);
    assert!(loops::loop_contains(&topo, ids[0], ids[1]));
}

#[test]
fn a_loop_touching_the_test_line_counts_as_containing() {
    // A V-shaped hole with its valley at (5, 5); the other loop's test point
    // (5.75, 5) sits on the line through the valley, which the hole touches
    // from both sides there: contained.
    let v_hole = [
        p3(5.0, 5.0, 0.0),
        p3(10.0, 10.0, 0.0),
        p3(10.0, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(0.0, 10.0, 0.0),
    ];
    let probe = [p3(5.5, 5.0, 0.0), p3(7.0, 5.0, 0.0), p3(6.0, 6.0, 0.0)];
    let (topo, ids) = polygon_face(&[&v_hole, &probe]);
    assert!(loops::loop_contains(&topo, ids[0], ids[1]));
}

#[test]
fn a_slit_loop_holds_every_other_loop() {
    // a loop running one edge there and back is a point loop: its role is
    // unknown and every other loop lies on its material side
    let (mut topo, ids) = polygon_face(&[&big_square()]);
    let face = topo.loop_(ids[0]).unwrap().face;
    let a = topo.add_vertex(p3(2.0, 2.0, 0.0));
    let b = topo.add_vertex(p3(3.0, 2.0, 0.0));
    let e = topo
        .add_edge(common::line(p3(2.0, 2.0, 0.0), p3(3.0, 2.0, 0.0)), a, b)
        .unwrap();
    let slit = topo.add_loop(face).unwrap();
    topo.add_coedge(e, slit, true).unwrap();
    topo.add_coedge(e, slit, false).unwrap();
    assert_eq!(loops::loop_type(&topo, slit), LoopType::Unknown);
    assert!(loops::loop_contains(&topo, slit, ids[0]));
}
