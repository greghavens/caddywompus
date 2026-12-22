//! Traversal queries on malformed topologies: a dangling seed or a dangling
//! neighbour must fail closed instead of panicking (the arena index has to be
//! resolved before it is used).

mod common;

use common::{line, p3, parts_from, unit_z_plane};
use cw_topology::{CoEdgeId, FaceId, Topology, traversal};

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
    // The first face misses neither of the other two uses.
    assert_eq!(traversal::adjacent_faces(&topo, f0), vec![f1, f2]);
    assert_eq!(traversal::adjacent_faces(&topo, f1), vec![f0, f2]);
    assert_eq!(traversal::adjacent_faces(&topo, f2), vec![f0, f1]);
    // Every seed floods the same connected set, whatever the order.
    assert_eq!(traversal::connected_faces(&topo, f0), vec![f0, f1, f2]);
    assert_eq!(traversal::connected_faces(&topo, f2), vec![f2, f0, f1]);
    assert_eq!(traversal::connected_faces(&topo, f1), vec![f1, f0, f2]);
    // The single-partner query keeps its documented first-other policy.
    assert_eq!(
        traversal::coedge_partner(&topo, CoEdgeId::new(0)),
        Some(CoEdgeId::new(1))
    );
}
