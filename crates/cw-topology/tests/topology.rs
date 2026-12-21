//! The arena's derived edge index: bulk edits through `parts_mut` must not
//! silently corrupt incidence, and the checked reconstruction path
//! (`rebuild_index`) must pick every stored co-edge up.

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
    topo.parts_mut().edges.push(Edge {
        curve: line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)),
        start: v0,
        end: v1,
    });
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
    topo.parts_mut().coedges.push(CoEdge {
        edge,
        in_loop: loop1,
        forward: false,
    });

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
        }],
        lumps: vec![Lump {
            shells: vec![shell, shell],
            body,
        }],
        shells: vec![Shell {
            faces: vec![FaceId::new(0), FaceId::new(1), FaceId::new(2)],
            lump,
            closed: false,
            void: false,
        }],
        faces: (0..3)
            .map(|_| Face {
                surface: unit_z_plane(),
                shell,
                loops: Vec::new(),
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
            },
            Body {
                lumps: vec![LumpId::new(1)],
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
                lump: LumpId::new(0),
                closed: false,
                void: false,
            },
            Shell {
                faces: vec![FaceId::new(1)],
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
            },
            Face {
                surface: unit_z_plane(),
                shell: ShellId::new(1),
                loops: Vec::new(),
            },
        ],
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    assert_eq!(topo.body_faces(BodyId::new(0)), vec![FaceId::new(0)]);
}
