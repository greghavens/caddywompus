//! Property tests: the validity check and the traversal queries never panic on
//! arbitrary (possibly dangling) entity sets, the derived back-references match
//! the co-edge list, and `reverse_loop` flips exactly the co-edges of the
//! existing loops.

mod common;

use common::{p3, v3};
use cw_geom::{Curve3D, Line3D, Plane, Surface};
use cw_math::Point3;
use cw_topology::{
    Body, BodyId, CoEdge, CoEdgeId, Edge, EdgeId, Face, FaceId, Loop, LoopId, Lump, LumpId, Shell,
    ShellId, Topology, TopologyParts, Vertex, VertexId, repair, traversal, validity,
};
use proptest::prelude::*;

fn points() -> impl Strategy<Value = Point3> {
    (any::<f64>(), any::<f64>(), any::<f64>()).prop_filter_map("finite", |(x, y, z)| {
        if x.is_finite() && y.is_finite() && z.is_finite() {
            Some(Point3::new(x, y, z))
        } else {
            None
        }
    })
}

fn curves() -> impl Strategy<Value = Curve3D> {
    prop_oneof![
        (points(), points()).prop_filter_map("distinct ends", |(a, b)| Line3D::create(a, b)
            .ok()
            .map(Curve3D::Line)),
        points().prop_map(|c| Curve3D::Circle(
            cw_geom::Circle3D::create_by_center(c, v3(0.0, 0.0, 1.0), 1.0).unwrap()
        )),
    ]
}

fn surfaces() -> impl Strategy<Value = Surface> {
    prop_oneof![
        Just(Surface::Plane(
            Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)).unwrap()
        )),
        Just(Surface::Plane(
            Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)).unwrap()
        )),
    ]
}

/// Random parts: every collection filled with arbitrary data, indices used as
/// given so dangling references are common. Loop co-edge lists are built from
/// the generated co-edges (each co-edge listed in exactly the loop its
/// `in_loop` names), which is what the reversal property needs.
fn parts() -> impl Strategy<Value = TopologyParts> {
    (
        prop::collection::vec(points(), 0..4),
        prop::collection::vec(curves(), 0..4),
        prop::collection::vec((any::<u32>(), any::<u32>(), any::<bool>()), 0..5),
        prop::collection::vec(any::<u32>(), 0..4),
        prop::collection::vec(
            (
                any::<u32>(),
                surfaces(),
                prop::collection::vec(any::<u32>(), 0..3),
            ),
            0..3,
        ),
        prop::collection::vec(
            (
                prop::collection::vec(any::<u32>(), 0..3),
                any::<u32>(),
                any::<bool>(),
            ),
            0..2,
        ),
        prop::collection::vec(
            (prop::collection::vec(any::<u32>(), 0..2), any::<u32>()),
            0..2,
        ),
        prop::collection::vec(prop::collection::vec(any::<u32>(), 0..2), 0..2),
    )
        .prop_map(
            |(
                vertices,
                edges,
                raw_coedges,
                raw_loops,
                raw_faces,
                raw_shells,
                raw_lumps,
                raw_bodies,
            )| {
                let coedges: Vec<CoEdge> = raw_coedges
                    .iter()
                    .map(|(e, l, f)| CoEdge::in_loop_of(EdgeId::new(*e), LoopId::new(*l), *f))
                    .collect();
                let loops: Vec<Loop> = raw_loops
                    .iter()
                    .enumerate()
                    .map(|(index, face)| Loop {
                        face: FaceId::new(*face),
                        coedges: coedges
                            .iter()
                            .enumerate()
                            .filter(|(_, c)| c.in_loop() == Some(LoopId::new(index as u32)))
                            .map(|(j, _)| CoEdgeId::new(j as u32))
                            .collect(),
                    })
                    .collect();
                let faces: Vec<Face> = raw_faces
                    .iter()
                    .map(|(shell, surface, loop_ids)| Face {
                        surface: surface.clone(),
                        shell: ShellId::new(*shell),
                        loops: loop_ids.iter().map(|l| LoopId::new(*l)).collect(),
                        stored_loop_order: Vec::new(),
                        reversed: false,
                        sides: cw_topology::FaceSides::Sheet,
                        stored_blend: None,
                    })
                    .collect();
                let shells: Vec<Shell> = raw_shells
                    .iter()
                    .map(|(face_ids, lump, closed)| Shell {
                        faces: face_ids.iter().map(|f| FaceId::new(*f)).collect(),
                        wires: Vec::new(),
                        lump: LumpId::new(*lump),
                        closed: *closed,
                        void: false,
                    })
                    .collect();
                let lumps: Vec<Lump> = raw_lumps
                    .iter()
                    .map(|(shell_ids, body)| Lump {
                        shells: shell_ids.iter().map(|s| ShellId::new(*s)).collect(),
                        body: BodyId::new(*body),
                    })
                    .collect();
                let bodies: Vec<Body> = raw_bodies
                    .iter()
                    .map(|lump_ids| Body {
                        lumps: lump_ids.iter().map(|l| LumpId::new(*l)).collect(),
                        wires: Vec::new(),
                    })
                    .collect();
                TopologyParts {
                    vertices: vertices.iter().map(|point| Vertex::new(*point)).collect(),
                    edges: edges
                        .iter()
                        .map(|curve| Edge {
                            curve: Some(curve.clone()),
                            start: VertexId::new(0),
                            end: VertexId::new(0),
                            reversed: false,
                            range: None,
                            coedge: None,
                            convexity: cw_topology::convexity::EdgeConvexity::Unknown,
                            tolerance: None,
                            stored_parameters: None,
                            stored_discontinuities: None,
                        })
                        .collect(),
                    coedges,
                    loops,
                    wires: Vec::new(),
                    faces,
                    shells,
                    lumps,
                    bodies,
                }
            },
        )
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// The check and every traversal query survive arbitrary entity sets:
    /// the seeds mix in-range ids with out-of-range ones (one past the arena
    /// and `u32::MAX`), so both the dangling-seed and the dangling-neighbour
    /// paths are exercised.
    #[test]
    fn check_and_traversal_never_panic(parts in parts()) {
        let topo = Topology::from_parts(parts);
        for problem in validity::check(&topo) {
            let _ = problem.spec_identifier();
            let _ = problem.to_string();
        }
        let out_of_range = |len: usize| vec![CoEdgeId::new(len as u32), CoEdgeId::new(u32::MAX)];
        for index in 0..topo.parts().coedges.len() {
            let coedge = CoEdgeId::new(index as u32);
            let _ = traversal::coedge_next(&topo, coedge);
            let _ = traversal::coedge_previous(&topo, coedge);
            let _ = traversal::coedge_partner(&topo, coedge);
        }
        for coedge in out_of_range(topo.parts().coedges.len()) {
            let _ = traversal::coedge_next(&topo, coedge);
            let _ = traversal::coedge_previous(&topo, coedge);
            let _ = traversal::coedge_partner(&topo, coedge);
        }
        let face_seeds: Vec<FaceId> = (0..topo.parts().faces.len())
            .map(|index| FaceId::new(index as u32))
            .chain([
                FaceId::new(topo.parts().faces.len() as u32),
                FaceId::new(u32::MAX),
            ])
            .collect();
        for face in face_seeds {
            let _ = traversal::adjacent_faces(&topo, face);
            let _ = traversal::connected_faces(&topo, face);
        }
        let _ = topo.is_manifold();
        for index in 0..topo.parts().edges.len() {
            let _ = topo.edge_faces(EdgeId::new(index as u32));
        }
        for edge in [
            EdgeId::new(topo.parts().edges.len() as u32),
            EdgeId::new(u32::MAX),
        ] {
            let _ = topo.edge_faces(edge);
        }
    }

    /// `from_parts` rebuilds the edge-to-co-edge back-reference exactly: the
    /// co-edges of an edge are, in order, the co-edges naming it.
    #[test]
    fn back_references_match(parts in parts()) {
        let topo = Topology::from_parts(parts);
        for index in 0..topo.parts().edges.len() {
            let edge = EdgeId::new(index as u32);
            let expected: Vec<u32> = topo
                .parts()
                .coedges
                .iter()
                .enumerate()
                .filter(|(_, c)| c.edge.index() == index as u32)
                .map(|(j, _)| j as u32)
                .collect();
            let actual: Vec<u32> = topo.edge_coedges(edge).iter().map(|c| c.index()).collect();
            prop_assert_eq!(actual, expected);
        }
    }

    /// `reverse_loop` flips exactly the co-edges of the existing loops (each
    /// generated co-edge is listed in exactly the loop its `in_loop` names).
    #[test]
    fn reverse_loop_flips_existing_loops(parts in parts()) {
        let before: Vec<bool> = parts.coedges.iter().map(|c| c.forward).collect();
        let loop_count = parts.loops.len();
        let mut topo = Topology::from_parts(parts);
        for index in 0..loop_count {
            repair::reverse_loop(&mut topo, LoopId::new(index as u32));
        }
        for (index, coedge) in topo.parts().coedges.iter().enumerate() {
            let flipped = coedge.in_loop().is_some_and(|l| (l.index() as usize) < loop_count);
            prop_assert_eq!(coedge.forward, before[index] != flipped);
        }
    }
}

/// A valid seed that reaches a dangling face through an edge partner: face
/// 0's loop and co-edges are all valid, but the edge's other co-edge lives
/// in a loop whose face id is past the arena. The adjacency must skip the
/// dangling neighbour (fail-closed) and the flood fill must stop there
/// instead of panicking. (Uniform random references dangle at the co-edge
/// or loop step long before the face id, so the path needs a fixed seed.)
#[test]
fn valid_seed_reaches_dangling_face_through_partner() {
    let parts = TopologyParts {
        loops: vec![
            Loop {
                face: FaceId::new(0),
                coedges: vec![CoEdgeId::new(0)],
            },
            Loop {
                face: FaceId::new(9), // past the arena: dangling
                coedges: vec![CoEdgeId::new(1)],
            },
        ],
        faces: vec![Face {
            surface: common::unit_z_plane(),
            shell: ShellId::new(0),
            loops: vec![LoopId::new(0)],
            stored_loop_order: Vec::new(),
            reversed: false,
            sides: cw_topology::FaceSides::Sheet,
            stored_blend: None,
        }],
        shells: vec![Shell {
            faces: vec![FaceId::new(0)],
            wires: Vec::new(),
            lump: LumpId::new(0),
            closed: false,
            void: false,
        }],
        lumps: vec![Lump {
            shells: vec![ShellId::new(0)],
            body: BodyId::new(0),
        }],
        bodies: vec![Body {
            lumps: vec![LumpId::new(0)],
            wires: Vec::new(),
        }],
        edges: vec![Edge {
            curve: Some(Curve3D::Line(
                Line3D::create(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap(),
            )),
            start: VertexId::new(0),
            end: VertexId::new(0),
            reversed: false,
            range: None,
            coedge: None,
            convexity: cw_topology::convexity::EdgeConvexity::Unknown,
            tolerance: None,
            stored_parameters: None,
            stored_discontinuities: None,
        }],
        coedges: vec![
            CoEdge::in_loop_of(EdgeId::new(0), LoopId::new(0), true),
            CoEdge::in_loop_of(EdgeId::new(0), LoopId::new(1), false),
        ],
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    let face = FaceId::new(0);
    assert_eq!(traversal::adjacent_faces(&topo, face), Vec::new());
    assert_eq!(traversal::connected_faces(&topo, face), vec![face]);
}
