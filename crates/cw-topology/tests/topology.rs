//! The arena: wires and their co-edge order, and the derived edge index.
//! Bulk edits through `parts_mut` must not silently corrupt incidence, and
//! the checked reconstruction path (`rebuild_index`) must pick every stored
//! co-edge up.

mod common;

use common::{line, p3, unit_z_plane};
use cw_topology::{
    Body, BodyId, CoEdge, Edge, EdgeId, Face, FaceId, Loop, Lump, LumpId, Shell, ShellId, Topology,
    TopologyParts, traversal,
};

/// The minimal ladder: body → lump → open shell → one face with one loop.
fn ladder(topo: &mut Topology) -> (cw_topology::FaceId, cw_topology::LoopId) {
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    (face, loop_id)
}

#[test]
fn add_coedge_grows_a_stale_cache_instead_of_dropping_incidence() {
    // A bulk edit grows the edge arena behind the cache's back ...
    let mut topo = Topology::new();
    let (_face, loop_id) = ladder(&mut topo);
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    topo.parts_mut().edges.push(Edge::new(
        line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)),
        v0,
        v1,
    ));
    let new_edge = EdgeId::new((topo.parts().edges.len() - 1) as u32);
    // ... then a co-edge is added on the new edge: the incidence must take
    // effect even though the cache had no slot for it.
    let co = topo.add_coedge(new_edge, loop_id, true).unwrap();
    assert_eq!(topo.edge_coedges(new_edge), &[co]);
}

#[test]
fn rebuild_index_picks_up_coedges_appended_through_parts_mut() {
    // Two faces sharing an edge; the second use is appended through
    // `parts_mut`, so the cache is stale until a rebuild.
    let mut topo = Topology::new();
    let (face0, loop0) = ladder(&mut topo);
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    topo.add_coedge(edge, loop0, true).unwrap();

    // Face 1 with a loop holding the second use of the edge, appended
    // wholesale through the mutable parts.
    let shell = topo.parts().faces[face0.index() as usize].shell;
    topo.parts_mut().faces.push(cw_topology::Face {
        surface: unit_z_plane(),
        shell,
        loops: Vec::new(),
        stored_loop_order: Vec::new(),
        reversed: false,
        sides: cw_topology::FaceSides::Sheet,
        stored_blend: None,
    });
    let face1 = FaceId::new((topo.parts().faces.len() - 1) as u32);
    let loop1 = cw_topology::LoopId::new(topo.parts().loops.len() as u32);
    let co1 = cw_topology::CoEdgeId::new(topo.parts().coedges.len() as u32);
    topo.parts_mut().loops.push(Loop {
        face: face1,
        coedges: vec![co1],
    });
    topo.parts_mut().faces[face1.index() as usize]
        .loops
        .push(loop1);
    topo.parts_mut()
        .coedges
        .push(CoEdge::in_loop_of(edge, loop1, false));

    // Before the rebuild the cache misses the appended use ...
    assert_eq!(topo.edge_coedges(edge), &[cw_topology::CoEdgeId::new(0)]);
    assert!(traversal::adjacent_faces(&topo, face0).is_empty());
    // ... and the checked reconstruction path picks every stored co-edge up.
    topo.rebuild_index();
    assert_eq!(
        traversal::adjacent_faces(&topo, face0),
        vec![face1],
        "rebuild_index missed co-edges appended via parts_mut"
    );
}

#[test]
fn body_faces_dedups_repeated_lumps_and_shells() {
    // Malformed parts: the body lists the same lump three times and the lump
    // lists the same shell twice. Without deduplication the expansion would
    // emit the shell's faces once per repetition (6x here, cubic in the
    // nesting on adversarial input); with it, each face appears once, in
    // first-occurrence order.
    let body = BodyId::new(0);
    let lump = LumpId::new(0);
    let shell = ShellId::new(0);
    let parts = TopologyParts {
        bodies: vec![Body {
            lumps: vec![lump, lump, lump],
            wires: Vec::new(),
        }],
        lumps: vec![Lump {
            shells: vec![shell, shell],
            body,
        }],
        shells: vec![Shell {
            faces: vec![FaceId::new(0), FaceId::new(1), FaceId::new(2)],
            wires: Vec::new(),
            lump,
            closed: false,
            void: false,
        }],
        faces: (0..3)
            .map(|_| Face {
                surface: unit_z_plane(),
                shell,
                loops: Vec::new(),
                stored_loop_order: Vec::new(),
                reversed: false,
                sides: cw_topology::FaceSides::Sheet,
                stored_blend: None,
            })
            .collect(),
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    assert_eq!(
        topo.body_faces(body),
        vec![FaceId::new(0), FaceId::new(1), FaceId::new(2)]
    );
}

#[test]
fn body_faces_requires_reciprocal_ownership_and_resolution() {
    // Malformed parts: the body lists a lump owned by another body, the lump
    // lists a shell owned by another lump, and the shell lists a dangling
    // face id. A borrowed entity must not contribute faces, and a dangling
    // face id must not be emitted: only the face that reciprocally belongs
    // to this body's own chain appears.
    let parts = TopologyParts {
        bodies: vec![
            Body {
                lumps: vec![LumpId::new(1), LumpId::new(0)],
                wires: Vec::new(),
            },
            Body {
                lumps: vec![LumpId::new(1)],
                wires: Vec::new(),
            },
        ],
        lumps: vec![
            Lump {
                shells: vec![ShellId::new(1), ShellId::new(0)],
                body: BodyId::new(0),
            },
            Lump {
                shells: Vec::new(),
                body: BodyId::new(1),
            },
        ],
        shells: vec![
            Shell {
                faces: vec![FaceId::new(0), FaceId::new(9)],
                wires: Vec::new(),
                lump: LumpId::new(0),
                closed: false,
                void: false,
            },
            Shell {
                faces: vec![FaceId::new(1)],
                wires: Vec::new(),
                lump: LumpId::new(1),
                closed: false,
                void: false,
            },
        ],
        faces: vec![
            Face {
                surface: unit_z_plane(),
                shell: ShellId::new(0),
                loops: Vec::new(),
                stored_loop_order: Vec::new(),
                reversed: false,
                sides: cw_topology::FaceSides::Sheet,
                stored_blend: None,
            },
            Face {
                surface: unit_z_plane(),
                shell: ShellId::new(1),
                loops: Vec::new(),
                stored_loop_order: Vec::new(),
                reversed: false,
                sides: cw_topology::FaceSides::Sheet,
                stored_blend: None,
            },
        ],
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    assert_eq!(topo.body_faces(BodyId::new(0)), vec![FaceId::new(0)]);
}

#[test]
fn rebuild_follows_reassigned_coedge_references() {
    // Review finding 2: bulk edits can reassign a stored reference — a
    // co-edge moved from one edge to another. The derived index must
    // follow the stored reference after a checked rebuild, not the edge
    // the co-edge originally started on.
    let mut topo = Topology::new();
    let (_face, loop_id) = ladder(&mut topo);
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), v1, v2)
        .unwrap();
    let c0 = topo.add_coedge(e0, loop_id, true).unwrap();
    let c1 = topo.add_coedge(e1, loop_id, true).unwrap();
    assert_eq!(topo.edge_coedges(e0), &[c0]);
    assert_eq!(topo.edge_coedges(e1), &[c1]);

    // Reassign the co-edge to the other edge through the mutable parts.
    topo.parts_mut().coedges[c0.index() as usize].edge = e1;
    // The stale cache still reports the original reference ...
    assert_eq!(topo.edge_coedges(e0), &[c0]);
    // ... until the checked reconstruction re-derives from storage.
    topo.rebuild_index();
    assert!(topo.edge_coedges(e0).is_empty());
    assert_eq!(topo.edge_coedges(e1), &[c0, c1]);
}

#[test]
fn reorder_breaks_id_identity_and_rebuild_follows_storage() {
    // Review finding 2: raw edits let ids change meaning. Swapping two
    // edge slots keeps every stored reference valid — the co-edges still
    // point at slots that exist — so the topology stays structurally
    // consistent, but an edge id now names a different curve. The derived
    // index follows the stored references, not the curves the ids used to
    // name.
    let mut topo = Topology::new();
    let (_face, loop_id) = ladder(&mut topo);
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let v3 = topo.add_vertex(p3(3.0, 0.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(2.0, 0.0, 0.0), p3(3.0, 0.0, 0.0)), v2, v3)
        .unwrap();
    let c0 = topo.add_coedge(e0, loop_id, true).unwrap();
    let c1 = topo.add_coedge(e1, loop_id, true).unwrap();
    assert_eq!(topo.edge(e0).unwrap().start, v0);
    assert_eq!(topo.edge(e1).unwrap().start, v2);

    // Swap the two edge slots through the mutable parts.
    topo.parts_mut().edges.swap(0, 1);

    // The ids resolve to the swapped curves as soon as the storage moves ...
    assert_eq!(topo.edge(EdgeId::new(0)).unwrap().start, v2);
    assert_eq!(topo.edge(EdgeId::new(1)).unwrap().start, v0);
    // ... while every stored reference still resolves: the reorder left no
    // dangling id, so a structurally consistent reorder stays valid and
    // only the meaning of the ids changed.
    assert_eq!(topo.edge_coedges(EdgeId::new(0)), &[c0]);
    assert_eq!(topo.edge_coedges(EdgeId::new(1)), &[c1]);
    // The checked reconstruction path accepts the reordered storage and
    // keeps the index consistent with the stored references.
    topo.rebuild_index();
    assert_eq!(topo.edge(EdgeId::new(0)).unwrap().start, v2);
    assert_eq!(topo.edge(EdgeId::new(1)).unwrap().start, v0);
    assert_eq!(topo.edge_coedges(EdgeId::new(0)), &[c0]);
    assert_eq!(topo.edge_coedges(EdgeId::new(1)), &[c1]);
}

#[test]
fn removal_shifts_ids_and_rebuild_skips_dangling_references() {
    // Review finding 2: removing a stored arena entry shifts every later
    // slot, and the rebuild silently skips co-edge references that no
    // longer resolve — it returns () and reports nothing. The removed
    // slot must not keep a bucket after the rebuild.
    let mut topo = Topology::new();
    let (_face, loop_id) = ladder(&mut topo);
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(2.0, 0.0, 0.0));
    let e0 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e1 = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), v1, v2)
        .unwrap();
    let e2 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), v0, v2)
        .unwrap();
    let c0 = topo.add_coedge(e0, loop_id, true).unwrap();
    let c1 = topo.add_coedge(e1, loop_id, true).unwrap();
    let c2 = topo.add_coedge(e2, loop_id, true).unwrap();

    // Remove the first edge through the mutable parts: every later slot
    // shifts down by one.
    topo.parts_mut().edges.remove(0);
    // The old second edge now sits in slot 0 ...
    assert_eq!(topo.edge(EdgeId::new(0)).unwrap().start, v1);
    // ... the removed slot no longer resolves ...
    assert!(topo.edge(EdgeId::new(2)).is_none());
    // ... while the stale cache still holds the co-edge that referenced it.
    assert_eq!(topo.edge_coedges(EdgeId::new(2)), &[c2]);
    // The rebuild drops the removed slot's bucket: the dangling reference
    // is silently skipped, not reported.
    topo.rebuild_index();
    assert_eq!(topo.edge_coedges(EdgeId::new(0)), &[c0]);
    assert_eq!(topo.edge_coedges(EdgeId::new(1)), &[c1]);
    assert!(topo.edge_coedges(EdgeId::new(2)).is_empty());
}

/// A body with one open wire of straight edges through `points`, its
/// co-edges added in `order` (indices into the chain of edges, each
/// forward). Returns the topology, the wire and the edges in chain order.
fn body_with_wire(
    points: &[cw_math::Point3],
    order: &[usize],
) -> (Topology, cw_topology::WireId, Vec<EdgeId>) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let wire = topo.add_wire(cw_topology::WireOwner::Body(body)).unwrap();
    let vertices: Vec<_> = points.iter().map(|&p| topo.add_vertex(p)).collect();
    let edges: Vec<EdgeId> = (1..points.len())
        .map(|i| {
            topo.add_edge(line(points[i - 1], points[i]), vertices[i - 1], vertices[i])
                .unwrap()
        })
        .collect();
    for &i in order {
        topo.add_wire_coedge(edges[i], wire, true).unwrap();
    }
    (topo, wire, edges)
}

#[test]
fn open_wire_on_a_body_is_valid_and_walks_in_chain_order() {
    let points = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)];
    let (topo, wire, edges) = body_with_wire(&points, &[0, 1]);
    let problems = cw_topology::validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    let walked: Vec<EdgeId> = traversal::wire_coedges(&topo, wire)
        .iter()
        .map(|&c| topo.coedge(c).unwrap().edge)
        .collect();
    assert_eq!(walked, edges);
    // wire co-edges bound no face
    assert!(topo.edge_faces(edges[0]).is_empty());
}

#[test]
fn wire_walk_follows_connections_not_storage_order() {
    let points = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
    ];
    // stored as first, last, middle: the walk from the first co-edge
    // reaches the middle edge before the last
    let (topo, wire, edges) = body_with_wire(&points, &[0, 2, 1]);
    let walked: Vec<EdgeId> = traversal::wire_coedges(&topo, wire)
        .iter()
        .map(|&c| topo.coedge(c).unwrap().edge)
        .collect();
    assert_eq!(walked, edges);
}

#[test]
fn wire_coedges_on_one_edge_enter_the_ring_after_the_stored_one() {
    // three wire uses of one edge are never sorted around it: each use
    // attached later enters right after the edge's stored co-edge
    let points = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)];
    let (mut topo, wire, edges) = body_with_wire(&points, &[0]);
    let first = topo.edge(edges[0]).unwrap().coedge.unwrap();
    let second = topo.add_wire_coedge(edges[0], wire, false).unwrap();
    let third = topo.add_wire_coedge(edges[0], wire, true).unwrap();
    assert_eq!(topo.edge(edges[0]).unwrap().coedge, Some(first));
    let ring = traversal::coedge_ring(&topo, edges[0]);
    assert_eq!(ring, [first, third, second]);
}

#[test]
fn an_open_wire_ends_at_co_edges_that_are_their_own_neighbours() {
    let points = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)];
    let (topo, wire, _) = body_with_wire(&points, &[0, 1]);
    let chain = topo.wire(wire).unwrap().coedges.clone();
    let (a, b) = (chain[0], chain[1]);
    assert_eq!(traversal::coedge_next(&topo, a), Some(b));
    assert_eq!(traversal::coedge_previous(&topo, b), Some(a));
    // the free ends point at themselves
    assert_eq!(traversal::coedge_previous(&topo, a), Some(a));
    assert_eq!(traversal::coedge_next(&topo, b), Some(b));
}

#[test]
fn a_closed_wire_runs_round() {
    let points = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)];
    let mut topo = Topology::new();
    let body = topo.add_body();
    let wire = topo.add_wire(cw_topology::WireOwner::Body(body)).unwrap();
    let vertices: Vec<_> = points.iter().map(|&p| topo.add_vertex(p)).collect();
    let chain: Vec<_> = (0..3)
        .map(|i| {
            let j = (i + 1) % 3;
            let edge = topo
                .add_edge(line(points[i], points[j]), vertices[i], vertices[j])
                .unwrap();
            topo.add_wire_coedge(edge, wire, true).unwrap()
        })
        .collect();
    assert_eq!(traversal::coedge_next(&topo, chain[2]), Some(chain[0]));
    assert_eq!(traversal::coedge_previous(&topo, chain[0]), Some(chain[2]));
}

#[test]
fn wire_without_coedges_is_rejected() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let wire = topo.add_wire(cw_topology::WireOwner::Body(body)).unwrap();
    let problems = cw_topology::validity::check(&topo);
    assert_eq!(
        problems,
        vec![cw_topology::TopologyError::WireWithoutCoedges {
            index: wire.index()
        }]
    );
}

#[test]
fn coedge_of_a_missing_wire_is_rejected() {
    let points = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)];
    let (mut topo, _, _) = body_with_wire(&points, &[0]);
    topo.parts_mut().coedges[0].owner = cw_topology::CoEdgeOwner::Wire(cw_topology::WireId::new(5));
    topo.rebuild_index();
    let problems = cw_topology::validity::check(&topo);
    assert!(
        problems.contains(&cw_topology::TopologyError::BrokenCoedgeStructure { index: 0 }),
        "{problems:?}"
    );
}

#[test]
fn edge_without_uses_is_not_a_problem() {
    let mut topo = Topology::new();
    let a = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(1.0, 0.0, 0.0));
    topo.add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), a, b)
        .unwrap();
    let problems = cw_topology::validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}
