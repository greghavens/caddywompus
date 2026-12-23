//! Traversal queries: the co-edge ring and partners around an edge, and
//! malformed topologies, where a dangling seed or a dangling neighbour must
//! fail closed instead of panicking.

mod common;

use common::{half_plane_fan, line, p3, parts_from, unit_z_plane};
use cw_topology::{CoEdgeId, FaceId, Topology, TopologyError, traversal, validity};

#[test]
fn dangling_seed_fails_closed_with_empty_flood() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    // The face arena holds exactly one face; a seed past it must not panic.
    assert!(traversal::connected_faces(&topo, FaceId::new(9)).is_empty());
    assert_eq!(traversal::connected_faces(&topo, face), vec![face]);
}

#[test]
fn dangling_neighbour_is_skipped_not_panicked() {
    // One real face with one loop holding a co-edge on edge 0; a second loop
    // on the same edge whose `face` field dangles past the face arena (the
    // shape a file reader can produce).
    let parts = parts_from(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],       // vertices
        &[line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0))], // edges
        &[(0, 0, true), (0, 1, false)],                // coedges: edge 0 in loops 0 and 1
        &[(0, vec![0]), (9, vec![1])], // loops: loop 0 -> face 0, loop 1 -> face 9 (dangles)
        &[(0, unit_z_plane(), vec![0])], // faces: face 0 -> loop 0
        &[(vec![0], 0, false)],        // shells
        &[(vec![0], 0)],               // lumps
        &[vec![0]],                    // bodies
    );
    let topo = Topology::from_parts(parts);
    let real = FaceId::new(0);
    // The adjacency fails closed: the dangling neighbour is skipped, not
    // reported as stored ...
    assert_eq!(traversal::adjacent_faces(&topo, real), Vec::new());
    // ... and the flood fill skips it instead of indexing out of bounds.
    assert_eq!(traversal::connected_faces(&topo, real), vec![real]);
}

#[test]
fn edge_used_more_than_twice_contributes_every_face_use() {
    // One edge used by three co-edges in three loops of three faces (the
    // non-manifold fan the full adjacency must not drop).
    let parts = parts_from(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],       // vertices
        &[line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0))], // edges
        &[(0, 0, true), (0, 1, false), (0, 2, true)],  // coedges: edge 0 in loops 0, 1, 2
        &[(0, vec![0]), (1, vec![1]), (2, vec![2])],   // loops: loop i -> face i
        &[
            (0, unit_z_plane(), vec![0]),
            (0, unit_z_plane(), vec![1]),
            (0, unit_z_plane(), vec![2]),
        ], // faces: face i -> loop i
        &[(vec![0, 1, 2], 0, false)],                  // shells
        &[(vec![0], 0)],                               // lumps
        &[vec![0]],                                    // bodies
    );
    let topo = Topology::from_parts(parts);
    let (f0, f1, f2) = (FaceId::new(0), FaceId::new(1), FaceId::new(2));
    // The first face misses neither of the other two uses. The faces come
    // in ring order: the coplanar uses tie in angle and the forward ones
    // (faces 0 and 2) come before the opposed one (face 1).
    assert_eq!(traversal::adjacent_faces(&topo, f0), vec![f2, f1]);
    assert_eq!(traversal::adjacent_faces(&topo, f1), vec![f0, f2]);
    assert_eq!(traversal::adjacent_faces(&topo, f2), vec![f0, f1]);
    // Every seed floods the same connected set, whatever the order.
    assert_eq!(traversal::connected_faces(&topo, f0), vec![f0, f2, f1]);
    assert_eq!(traversal::connected_faces(&topo, f2), vec![f2, f0, f1]);
    assert_eq!(traversal::connected_faces(&topo, f1), vec![f1, f0, f2]);
    // All three faces lie in one plane: the two forward uses turn into
    // their faces the same way (a tie, kept in insertion order) and the
    // opposed use the other way, so the ring is 0, 2, 1.
    assert_eq!(
        traversal::coedge_ring(&topo, cw_topology::EdgeId::new(0)),
        vec![CoEdgeId::new(0), CoEdgeId::new(2), CoEdgeId::new(1)]
    );
    assert_eq!(
        traversal::coedge_partner(&topo, CoEdgeId::new(0)),
        Some(CoEdgeId::new(2))
    );
}

#[test]
fn partner_on_a_non_manifold_edge_is_the_next_face_around_it() {
    // Three faces around the x axis at 0, 240 and 120 degrees, inserted in
    // that order: the ring is sorted by angle about the edge, so each
    // co-edge's partner is the next face anticlockwise about the edge's
    // direction, the last wrapping to the first.
    let third = std::f64::consts::TAU / 3.0;
    let (topo, edge, uses) = half_plane_fan(&[(0.0, true), (2.0 * third, false), (third, true)]);
    let (at_0, at_240, at_120) = (uses[0], uses[1], uses[2]);
    assert_eq!(
        traversal::coedge_ring(&topo, edge),
        vec![at_0, at_120, at_240]
    );
    assert_eq!(traversal::coedge_partner(&topo, at_0), Some(at_120));
    assert_eq!(traversal::coedge_partner(&topo, at_120), Some(at_240));
    assert_eq!(traversal::coedge_partner(&topo, at_240), Some(at_0));
}

#[test]
fn alternating_four_face_ring_is_valid() {
    // four single-sided faces at right angles, inserted out of order, their
    // senses alternating around the edge: the non-manifold edge is valid
    let quarter = std::f64::consts::FRAC_PI_2;
    let (topo, edge, uses) = half_plane_fan(&[
        (0.0, true),
        (2.0 * quarter, true),
        (quarter, false),
        (3.0 * quarter, false),
    ]);
    assert_eq!(
        traversal::coedge_ring(&topo, edge),
        vec![uses[0], uses[2], uses[1], uses[3]]
    );
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert!(!topo.is_manifold());
}

#[test]
fn ring_out_of_alternation_is_reported() {
    // the same four faces with two neighbours around the edge both forward
    let quarter = std::f64::consts::FRAC_PI_2;
    let (topo, edge, _) = half_plane_fan(&[
        (0.0, true),
        (quarter, true),
        (2.0 * quarter, false),
        (3.0 * quarter, false),
    ]);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::MisorientedFaces {
            index: edge.index()
        }),
        "{problems:?}"
    );
}

#[test]
fn two_uses_pair_up_and_a_single_use_has_no_partner() {
    let (topo, _, uses) = half_plane_fan(&[(0.0, true), (1.0, false)]);
    assert_eq!(traversal::coedge_partner(&topo, uses[0]), Some(uses[1]));
    assert_eq!(traversal::coedge_partner(&topo, uses[1]), Some(uses[0]));
    let (topo, _, uses) = half_plane_fan(&[(0.0, true)]);
    assert_eq!(traversal::coedge_partner(&topo, uses[0]), None);
}

#[test]
fn two_uses_running_the_same_way_on_single_sided_faces_are_reported() {
    let (topo, edge, _) = half_plane_fan(&[(0.0, true), (1.0, true)]);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::MisorientedFaces {
            index: edge.index()
        }),
        "{problems:?}"
    );
}
