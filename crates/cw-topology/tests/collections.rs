//! The entity collections: order, membership and repeats.

mod common;

use common::{build_box, line, p3, unit_cylinder, unit_z_plane, v3};
use cw_geom::{Circle3D, Curve3D};
use cw_topology::{Topology, WireOwner, traversal};

#[test]
fn body_edges_list_face_edges_then_wire_edges() {
    // a box plus a wire of two lines owned by the body: the twelve face
    // edges in face, loop and co-edge order, then the two wire edges
    let mut model = build_box();
    let topo = &mut model.topo;
    let a = topo.add_vertex(p3(5.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(6.0, 0.0, 0.0));
    let c = topo.add_vertex(p3(7.0, 0.0, 0.0));
    let ab = topo
        .add_edge(line(p3(5.0, 0.0, 0.0), p3(6.0, 0.0, 0.0)), a, b)
        .unwrap();
    let bc = topo
        .add_edge(line(p3(6.0, 0.0, 0.0), p3(7.0, 0.0, 0.0)), b, c)
        .unwrap();
    let wire = topo.add_wire(WireOwner::Body(model.body)).unwrap();
    topo.add_wire_coedge(ab, wire, true).unwrap();
    topo.add_wire_coedge(bc, wire, true).unwrap();
    let edges = topo.body_edges(model.body);
    assert_eq!(edges.len(), 14);
    let mut expected = Vec::new();
    for &f in &model.faces {
        for e in topo.face_edges(f) {
            if !expected.contains(&e) {
                expected.push(e);
            }
        }
    }
    expected.extend([ab, bc]);
    assert_eq!(edges, expected);
    assert_eq!(topo.body_wires(model.body), vec![wire]);
}

/// A square face on z = 0 with corners v0..v3; edge 1 is stored from v2
/// to v1 and used reversed, and edge 0 is stored from v1 to v0 (used
/// reversed) when `e0_reversed`.
fn square(e0_reversed: bool) -> (Topology, cw_topology::FaceId, Vec<cw_topology::VertexId>) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let l = topo.add_loop(face).unwrap();
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
    ];
    let v: Vec<_> = pts.iter().map(|&p| topo.add_vertex(p)).collect();
    let e0 = if e0_reversed {
        topo.add_edge(line(pts[1], pts[0]), v[1], v[0]).unwrap()
    } else {
        topo.add_edge(line(pts[0], pts[1]), v[0], v[1]).unwrap()
    };
    let e1 = topo.add_edge(line(pts[2], pts[1]), v[2], v[1]).unwrap();
    let e2 = topo.add_edge(line(pts[2], pts[3]), v[2], v[3]).unwrap();
    let e3 = topo.add_edge(line(pts[3], pts[0]), v[3], v[0]).unwrap();
    topo.add_coedge(e0, l, !e0_reversed).unwrap();
    topo.add_coedge(e1, l, false).unwrap();
    topo.add_coedge(e2, l, true).unwrap();
    topo.add_coedge(e3, l, true).unwrap();
    (topo, face, v)
}

#[test]
fn face_vertices_chain_from_the_first_edge() {
    for e0_reversed in [false, true] {
        let (topo, face, v) = square(e0_reversed);
        assert_eq!(topo.face_vertices(face), v, "e0 reversed: {e0_reversed}");
    }
}

#[test]
fn a_circle_face_has_its_one_vertex() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let l = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
    );
    let e = topo.add_edge(circle, v, v).unwrap();
    topo.add_coedge(e, l, true).unwrap();
    assert_eq!(topo.face_vertices(face), vec![v]);
}

#[test]
fn a_seam_is_listed_once_by_its_face_and_twice_by_its_loop() {
    // the cylinder side in the seam form: bottom rim, seam up, top rim
    // back, seam down
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    let l = topo.add_loop(face).unwrap();
    let vb = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let vt = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let rim = |z: f64| {
        Curve3D::Circle(
            Circle3D::create_by_center(p3(0.0, 0.0, z), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
        )
    };
    let bottom = topo.add_edge(rim(0.0), vb, vb).unwrap();
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), vb, vt)
        .unwrap();
    let top = topo.add_edge(rim(1.0), vt, vt).unwrap();
    topo.add_coedge(bottom, l, true).unwrap();
    topo.add_coedge(seam, l, true).unwrap();
    topo.add_coedge(top, l, false).unwrap();
    topo.add_coedge(seam, l, false).unwrap();
    assert_eq!(topo.face_edges(face), vec![bottom, seam, top]);
    assert_eq!(topo.loop_edges(l), vec![bottom, seam, top, seam]);
    assert_eq!(topo.face_vertices(face), vec![vb, vt]);
    assert_eq!(topo.edge_faces(seam), vec![face]);
}

#[test]
fn shell_edges_leave_out_wire_edges() {
    // a shell holding only a wire of two lines: the shell has no edges, the
    // body two
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let a = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let c = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let ab = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), a, b)
        .unwrap();
    let bc = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), b, c)
        .unwrap();
    let wire = topo.add_wire(WireOwner::Shell(shell)).unwrap();
    topo.add_wire_coedge(ab, wire, true).unwrap();
    topo.add_wire_coedge(bc, wire, true).unwrap();
    assert!(topo.shell_edges(shell).is_empty());
    assert_eq!(topo.body_edges(body), vec![ab, bc]);
    assert_eq!(topo.shell_wire(shell), Some(wire));
    assert_eq!(topo.wire_vertices(wire), vec![a, b, c]);
}

#[test]
fn body_wires_list_the_body_s_own_then_its_shells() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let in_shell = topo.add_wire(WireOwner::Shell(shell)).unwrap();
    let own = topo.add_wire(WireOwner::Body(body)).unwrap();
    assert_eq!(topo.body_wires(body), vec![own, in_shell]);
}

#[test]
fn faces_sharing_two_edges_are_adjacent_twice() {
    // two half-disc faces of one plane sharing a diameter and an arc: each
    // lists the other once per shared edge
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let a = topo.add_face(unit_z_plane(), shell).unwrap();
    let b = topo.add_face(unit_z_plane(), shell).unwrap();
    let la = topo.add_loop(a).unwrap();
    let lb = topo.add_loop(b).unwrap();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let e = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let f = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(0.0, 0.0, 0.0)), v1, v0)
        .unwrap();
    topo.add_coedge(e, la, true).unwrap();
    topo.add_coedge(f, la, true).unwrap();
    topo.add_coedge(f, lb, false).unwrap();
    topo.add_coedge(e, lb, false).unwrap();
    assert_eq!(traversal::adjacent_faces(&topo, a), vec![b, b]);
}

#[test]
fn vertex_edges_walk_the_fan_from_the_stored_edge() {
    // a box corner: three edges and three faces meet there, and the walk
    // starts at the first edge built at the vertex
    let model = build_box();
    let topo = &model.topo;
    let corner = cw_topology::VertexId::new(0);
    let stored = topo.vertex(corner).unwrap().edges.clone();
    assert_eq!(stored.len(), 1);
    let first_built = topo
        .parts()
        .edges
        .iter()
        .position(|e| e.start == corner || e.end == corner)
        .unwrap();
    assert_eq!(stored[0].index() as usize, first_built);
    let edges = topo.vertex_edges(corner);
    assert_eq!(edges.len(), 3);
    assert_eq!(edges[0], stored[0]);
    for e in &edges {
        let edge = topo.edge(*e).unwrap();
        assert!(edge.start == corner || edge.end == corner);
    }
    assert_eq!(topo.vertex_faces(corner).len(), 3);
}

/// Two triangles of one open shell touching only at the origin, the second
/// built after the first.
fn bowtie() -> (Topology, cw_topology::VertexId, Vec<cw_topology::EdgeId>) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let o = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let mut second_fan = Vec::new();
    for (k, (a, b)) in [
        (p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)),
        (p3(-1.0, 0.0, 0.0), p3(-1.0, -1.0, 0.0)),
    ]
    .into_iter()
    .enumerate()
    {
        let face = topo.add_face(unit_z_plane(), shell).unwrap();
        let l = topo.add_loop(face).unwrap();
        let (va, vb) = (topo.add_vertex(a), topo.add_vertex(b));
        let origin = p3(0.0, 0.0, 0.0);
        for (s, e, ps, pe) in [(o, va, origin, a), (va, vb, a, b), (vb, o, b, origin)] {
            let edge = topo.add_edge(line(ps, pe), s, e).unwrap();
            topo.add_coedge(edge, l, true).unwrap();
            if k == 1 && (s == o || e == o) {
                second_fan.push(edge);
            }
        }
    }
    (topo, o, second_fan)
}

#[test]
fn a_vertex_storing_one_fan_reaches_only_that_fan() {
    let (mut topo, o, second_fan) = bowtie();
    // the vertex stores the first edge built at it: only the first
    // triangle's fan is reached
    assert_eq!(topo.vertex_edges(o).len(), 2);
    assert_eq!(topo.vertex_faces(o).len(), 1);
    // storing the second fan as well reaches both
    topo.add_vertex_edge(o, second_fan[0]).unwrap();
    assert_eq!(topo.vertex_edges(o).len(), 4);
    assert_eq!(topo.vertex_faces(o).len(), 2);
    // setting the edge replaces what the vertex stored
    topo.set_vertex_edge(o, second_fan[0]).unwrap();
    let edges = topo.vertex_edges(o);
    assert_eq!(edges.len(), 2);
    assert!(edges.iter().all(|e| second_fan.contains(e)));
}
