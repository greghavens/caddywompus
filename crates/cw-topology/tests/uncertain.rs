//! Ignored tests pinning the behaviour choices listed in `UNCERTAIN.md`. Each
//! test asserts the current behaviour; to confirm an item, run the described
//! check in Fusion, update the code if needed and remove the `#[ignore]`.

mod common;

use common::{line, p3, unit_cylinder, unit_sphere, v3};
use cw_geom::{Circle3D, Curve3D};
use cw_topology::{
    CoEdge, CoEdgeId, Edge, EdgeId, LoopId, Topology, TopologyError, TopologyParts, VertexId,
    traversal, validity,
};

/// Spec section 6.7: which loop of a two-loop periodic face reports `isOuter`
/// is unconfirmed. This crate models a seam face as one loop running the seam
/// edge twice in opposite directions plus the closed rim circles ("model A");
/// compare with Fusion's loop layout for a full cylinder side.
#[test]
#[ignore = "UNCERTAIN: periodic face loop layout (spec section 6.7)"]
fn periodic_faces_use_one_seam_loop() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();
    // The two rims are distinct closed circles: the lower at z = 0 through
    // v0, the upper at z = 1 through v1, so the loop chains
    // seam+ -> rim1+ -> seam- -> rim0+.
    let rim0 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v0,
            v0,
        )
        .unwrap();
    let rim1 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v1,
            v1,
        )
        .unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(rim1, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    topo.add_coedge(rim0, loop_id, true).unwrap();
    // one loop, valid; the face carries no isOuter choice of its own
    assert_eq!(topo.face_loops(face).len(), 1);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

/// Spec section 6.8: which co-edge `partner` returns for a non-manifold edge
/// (more than two co-edges) is unconfirmed. This crate returns the first other
/// co-edge in edge (back-reference) order; compare with Fusion.
#[test]
#[ignore = "UNCERTAIN: partner on non-manifold edges (spec section 6.8)"]
fn partner_on_nonmanifold_edge_returns_first_other() {
    let parts = TopologyParts {
        // one edge for the three co-edges to share: without it the back
        // reference index is empty and every partner is None
        edges: vec![Edge {
            curve: line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)),
            start: VertexId::new(0),
            end: VertexId::new(1),
        }],
        coedges: vec![
            CoEdge {
                edge: EdgeId::new(0),
                in_loop: LoopId::new(0),
                forward: true,
            },
            CoEdge {
                edge: EdgeId::new(0),
                in_loop: LoopId::new(0),
                forward: false,
            },
            CoEdge {
                edge: EdgeId::new(0),
                in_loop: LoopId::new(0),
                forward: true,
            },
        ],
        ..TopologyParts::default()
    };
    let topo = Topology::from_parts(parts);
    // the first other co-edge in back-reference order, for every co-edge
    assert_eq!(
        traversal::coedge_partner(&topo, CoEdgeId::new(0)),
        Some(CoEdgeId::new(1))
    );
    assert_eq!(
        traversal::coedge_partner(&topo, CoEdgeId::new(1)),
        Some(CoEdgeId::new(0))
    );
    assert_eq!(
        traversal::coedge_partner(&topo, CoEdgeId::new(2)),
        Some(CoEdgeId::new(0))
    );
}

/// Outcome code 37 (vertex data mismatch with edge geometry) is deferred: a
/// degenerate edge keeps a stand-in curve even when the curve does not pass
/// through its vertex, and the check does not compare the two; compare with
/// Fusion's code 37 behaviour. (cw-geom factories reject coincident line ends
/// and zero radii, so no real curve exists for a zero-length edge.)
#[test]
#[ignore = "UNCERTAIN: degenerate edge curve binding (outcome code 37)"]
fn degenerate_edge_curve_is_unchecked() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    // the curve runs far away from the pole it is supposed to start and end at
    let stand_in = topo
        .add_edge(line(p3(100.0, 0.0, 0.0), p3(200.0, 0.0, 0.0)), pole, pole)
        .unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(stand_in, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

/// Construction-spec test 56 notes nested/touching loop ambiguity. This crate
/// treats a loop touching the outer loop (a vertex or segment on its boundary)
/// as not inside; compare with Fusion's treatment of touching inner loops.
#[test]
#[ignore = "UNCERTAIN: touching loops (construction-spec test 56)"]
fn touching_loops_are_rejected() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(common::unit_z_plane(), shell).unwrap();
    let outer = topo.add_loop(face).unwrap();
    let inner = topo.add_loop(face).unwrap();
    // outer square (0,0)-(4,0)-(4,4)-(0,4), counter-clockwise
    let o = [
        p3(0.0, 0.0, 0.0),
        p3(4.0, 0.0, 0.0),
        p3(4.0, 4.0, 0.0),
        p3(0.0, 4.0, 0.0),
    ];
    let mut ov = Vec::new();
    for pt in o {
        ov.push(topo.add_vertex(pt));
    }
    for i in 0..4 {
        let e = topo
            .add_edge(line(o[i], o[(i + 1) % 4]), ov[i], ov[(i + 1) % 4])
            .unwrap();
        topo.add_coedge(e, outer, true).unwrap();
    }
    // inner triangle whose segment (4,1)-(4,0) lies on the outer edge x = 4
    let t = [p3(4.0, 0.0, 0.0), p3(5.0, 0.0, 0.0), p3(4.0, 1.0, 0.0)];
    let mut tv = Vec::new();
    for pt in t {
        tv.push(topo.add_vertex(pt));
    }
    for i in 0..3 {
        let e = topo
            .add_edge(line(t[i], t[(i + 1) % 3]), tv[i], tv[(i + 1) % 3])
            .unwrap();
        topo.add_coedge(e, inner, true).unwrap();
    }
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: inner.index(),
            outer: outer.index(),
        }),
        "{problems:?}"
    );
}

/// Loop containment (inner inside outer) needs p-curves on non-planar faces
/// and is deferred to the construction round: on a non-planar face the check
/// skips it entirely, even for an inner loop far outside the outer loop;
/// compare with Fusion's containment behaviour on curved faces.
#[test]
#[ignore = "UNCERTAIN: non-planar loop containment (p-curves deferred)"]
fn non_planar_containment_is_skipped() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    // the outer loop: the seam model (one loop, seam twice, the two closed
    // rims distinct so the loop chains: seam+ -> rim1+ -> seam- -> rim0+)
    let outer = topo.add_loop(face).unwrap();
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();
    let rim0 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v0,
            v0,
        )
        .unwrap();
    let rim1 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v1,
            v1,
        )
        .unwrap();
    topo.add_coedge(seam, outer, true).unwrap();
    topo.add_coedge(rim1, outer, true).unwrap();
    topo.add_coedge(seam, outer, false).unwrap();
    topo.add_coedge(rim0, outer, true).unwrap();
    // an "inner" loop far away from the cylinder: skipped on a curved face
    let inner = topo.add_loop(face).unwrap();
    let far = topo.add_vertex(p3(11.0, 0.0, 0.0));
    let far_edge = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(10.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            far,
            far,
        )
        .unwrap();
    topo.add_coedge(far_edge, inner, true).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}
