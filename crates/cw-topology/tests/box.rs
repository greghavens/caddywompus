//! The unit box: entity counts, validity, solidness, traversal and adjacency.

mod common;

use common::build_box;
use cw_topology::{CoEdgeId, LoopId, traversal, validity};

#[test]
fn box_entity_counts() {
    let model = build_box();
    let parts = model.topo.parts();
    assert_eq!(parts.vertices.len(), 8);
    assert_eq!(parts.edges.len(), 12);
    assert_eq!(parts.coedges.len(), 24);
    assert_eq!(parts.loops.len(), 6);
    assert_eq!(parts.faces.len(), 6);
    assert_eq!(parts.shells.len(), 1);
    assert_eq!(parts.lumps.len(), 1);
    assert_eq!(parts.bodies.len(), 1);
    // every edge carries exactly two co-edges
    for edge in &model.edges {
        assert_eq!(model.topo.edge_coedges(*edge).len(), 2);
    }
    // every face carries one loop of four co-edges
    for face in &model.faces {
        assert_eq!(model.topo.face_loops(*face).len(), 1);
        let loop_id = model.topo.face_loops(*face)[0];
        assert_eq!(model.topo.loop_coedges(loop_id).len(), 4);
    }
}

#[test]
fn box_is_valid_and_solid() {
    let model = build_box();
    let problems = validity::check(&model.topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert!(model.topo.is_manifold());
    assert!(model.topo.is_solid(model.body).unwrap());
    assert_eq!(model.topo.body_faces(model.body).len(), 6);
}

#[test]
fn box_loops_cycle() {
    let model = build_box();
    for loop_index in 0..model.topo.parts().loops.len() {
        let loop_id = LoopId::new(loop_index as u32);
        let first = model.topo.loop_coedges(loop_id)[0];
        let mut walk = first;
        for _ in 0..4 {
            let next = traversal::coedge_next(&model.topo, walk).unwrap();
            assert_eq!(traversal::coedge_previous(&model.topo, next).unwrap(), walk);
            walk = next;
        }
        // four steps through the loop come back to the start
        assert_eq!(walk, first);
    }
}

#[test]
fn box_partners_and_adjacency() {
    let model = build_box();
    // every co-edge has a partner on another face (the box is closed)
    for index in 0..model.topo.parts().coedges.len() {
        let coedge = CoEdgeId::new(index as u32);
        let partner = traversal::coedge_partner(&model.topo, coedge).unwrap();
        assert_ne!(partner, coedge);
        let face_of = |c: CoEdgeId| {
            model
                .topo
                .coedge(c)
                .and_then(|x| x.in_loop())
                .and_then(|l| model.topo.loop_(l))
                .map(|l| l.face)
                .unwrap()
        };
        assert_ne!(face_of(coedge), face_of(partner));
    }
    // the bottom face borders four faces and none of them is itself
    let bottom = model.faces[0];
    let adjacent = traversal::adjacent_faces(&model.topo, bottom);
    assert_eq!(adjacent.len(), 4);
    assert!(!adjacent.contains(&bottom));
    // the flood fill reaches all six faces
    let connected = traversal::connected_faces(&model.topo, bottom);
    assert_eq!(connected.len(), 6);
    assert!(connected.contains(&bottom));
}

#[test]
fn box_edge_faces() {
    let model = build_box();
    // every edge borders exactly two distinct faces
    for edge in &model.edges {
        let faces = model.topo.edge_faces(*edge);
        assert_eq!(faces.len(), 2);
        assert_ne!(faces[0], faces[1]);
    }
    // the first edge (bottom, y = 0) borders the bottom and the front face
    let faces = model.topo.edge_faces(model.edges[0]);
    assert!(faces.contains(&model.faces[0]));
    assert!(faces.contains(&model.faces[1]));
}
