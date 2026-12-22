//! Ignored tests pinning the behaviour choices listed in `UNCERTAIN.md`. Each
//! test asserts the current behaviour; to confirm an item, run the described
//! check in Fusion, update the code if needed and remove the `#[ignore]`.

mod common;

use common::{line, p3, unit_cylinder, unit_sphere, unit_z_plane, v3};
use cw_geom::{Circle3D, Curve3D};
use cw_math::Point3;
use cw_topology::{
    CoEdge, CoEdgeId, Edge, EdgeId, LoopId, Topology, TopologyError, TopologyParts, Vertex,
    VertexId, repair, traversal, validity,
};

/// Spec section 6.7 confirms a face on a closed periodic surface such as a
/// full cylinder side can have two loops and no inner loop, both reporting
/// `isOuter` true. This crate models a seam face as one loop running the seam
/// edge twice in opposite directions plus the closed rim circles ("model A");
/// compare with Fusion's loop layout for a full cylinder side.
#[test]
#[ignore = "UNCERTAIN: periodic face loop layout (spec section 6.7) — seam machinery seen, loop count not settled; pin stands"]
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
#[ignore = "UNCERTAIN: partner on non-manifold edges (spec section 6.8) — kernel stores partner; pin stands"]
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

/// The outcome-code-37 agreement check applies to every bounded edge, but a
/// degenerate edge keeps a stand-in curve even when the curve does not pass
/// through its vertex (the cw-geom factories reject coincident line ends and
/// zero radii, so no real curve exists for a zero-length edge); compare with
/// Fusion's code 37 behaviour for collapsed pole geometry.
#[test]
#[ignore = "UNCERTAIN: degenerate edge curve binding (pole geometry, outcome code 37 exempt) — kernel refuses curve props on degen; pin stands"]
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
/// Both fixtures are otherwise-contained: every inner-loop point lies inside
/// the square or on its boundary, so a rejection can only come from the
/// boundary contact itself — fixture 1 touches at a single vertex on an outer
/// segment, fixture 2 shares a whole segment with an outer edge.
#[test]
#[ignore = "UNCERTAIN: touching loops (construction-spec test 56) — strict side test is one containment branch; boundary-contact verdict open; pin stands"]
fn touching_loops_are_rejected() {
    // outer square (0,0)-(4,0)-(4,4)-(0,4), counter-clockwise, on the z plane
    let o = [
        p3(0.0, 0.0, 0.0),
        p3(4.0, 0.0, 0.0),
        p3(4.0, 4.0, 0.0),
        p3(0.0, 4.0, 0.0),
    ];
    let build = |inner_pts: [Point3; 3]| {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, false).unwrap();
        let face = topo.add_face(common::unit_z_plane(), shell).unwrap();
        let outer = topo.add_loop(face).unwrap();
        let inner = topo.add_loop(face).unwrap();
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
        let mut tv = Vec::new();
        for pt in inner_pts {
            tv.push(topo.add_vertex(pt));
        }
        for i in 0..3 {
            let e = topo
                .add_edge(
                    line(inner_pts[i], inner_pts[(i + 1) % 3]),
                    tv[i],
                    tv[(i + 1) % 3],
                )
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
    };
    // fixture 1 — vertex contact: (2,0) lies on the outer bottom edge; the
    // other two vertices and both remaining segments are strictly inside
    build([p3(2.0, 0.0, 0.0), p3(3.0, 1.0, 0.0), p3(1.0, 1.0, 0.0)]);
    // fixture 2 — shared-segment contact: the segment (1,0)-(3,0) lies along
    // the outer bottom edge; the rest of the loop is strictly inside
    build([p3(1.0, 0.0, 0.0), p3(3.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)]);
}

/// Loop containment (inner inside outer) needs p-curves on non-planar faces
/// and is deferred to the construction round: on a non-planar face the check
/// skips it entirely, even for an inner loop far outside the outer loop;
/// compare with Fusion's containment behaviour on curved faces.
#[test]
#[ignore = "UNCERTAIN: non-planar loop containment (p-curves deferred) — kernel containment on curved faces is classification-dependent; pin stands"]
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

/// Review finding 11 (spec sections 6.6-6.8): the model stores no face sense,
/// no loop role and no co-edge trim data. A reversed face is expressible only
/// by reversing the loop winding — the face entity is unchanged — and a co-edge
/// carries no UV trim. This pin is a winding regression: it exercises the
/// reversal path only and cannot establish the absence of trim fields or of a
/// loop role; compare with Fusion's face sense, loop role and trim retention
/// before adding the fields (UNCERTAIN.md item 6).
#[test]
#[ignore = "UNCERTAIN: face sense, loop role and trim data (finding 11, spec 6.6-6.8) — winding-reversal regression only; trim and loop-role storage unproven by this pin; pin stands"]
fn face_sense_and_trim_are_not_stored() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    // square (0,0)-(1,0)-(1,1)-(0,1), counter-clockwise seen from +Z
    let o = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
    ];
    let mut ov = Vec::new();
    for pt in o {
        ov.push(topo.add_vertex(pt));
    }
    for i in 0..4 {
        let e = topo
            .add_edge(line(o[i], o[(i + 1) % 4]), ov[i], ov[(i + 1) % 4])
            .unwrap();
        topo.add_coedge(e, loop_id, true).unwrap();
    }
    // the only way to express the reversed face: flip the winding
    repair::reverse_loop(&mut topo, loop_id);
    // the face entity itself is unchanged: no sense, no loop role
    let after = topo.face(face).unwrap();
    assert_eq!(after.surface, unit_z_plane());
    assert_eq!(after.loops, vec![loop_id]);
    // the reversal lives entirely in the co-edge flags
    assert!(
        topo.loop_coedges(loop_id)
            .iter()
            .all(|&c| !topo.coedge(c).unwrap().forward)
    );
}

/// Review finding 12 (spec sections 6.8, 6.11): a wire body has no owner for
/// its edges — every co-edge must name a face loop, so a wire use is
/// representable only as a co-edge with a dangling loop reference, which the
/// validity check fails closed; compare with Fusion's wire topology before
/// adding a wire owner (UNCERTAIN.md item 7).
#[test]
#[ignore = "UNCERTAIN: wire bodies cannot own edges (finding 12, spec 6.8/6.11) — kernel wire-owner chain; pin stands"]
fn wire_edges_have_no_owner() {
    let topo = Topology::from_parts(TopologyParts {
        vertices: vec![
            Vertex {
                point: p3(0.0, 0.0, 0.0),
            },
            Vertex {
                point: p3(1.0, 0.0, 0.0),
            },
        ],
        edges: vec![Edge {
            curve: line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)),
            start: VertexId::new(0),
            end: VertexId::new(1),
        }],
        coedges: vec![CoEdge {
            edge: EdgeId::new(0),
            in_loop: LoopId::new(0), // no loop exists: no wire owner to name
            forward: true,
        }],
        ..TopologyParts::default()
    });
    let problems = validity::check(&topo);
    // the wire use fails closed as a dangling loop reference
    assert!(
        problems.contains(&TopologyError::InconsistentCoedges { index: 0 }),
        "{problems:?}"
    );
}

/// Review finding 13: the seam rule requires periodicity (U or V) and an
/// opposed pair, but cannot check that the seam edge lies across the
/// periodic direction — that needs the co-edges' UV trim data (item 6).
/// This crate accepts an opposed pair even when the edge is nowhere near
/// the surface; compare with Fusion's seam validation.
#[test]
#[ignore = "UNCERTAIN: seam direction and trim straddling need UV trim data — kernel checks seam placement; pin stands"]
fn seam_edge_off_the_surface_is_accepted() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    // a radius-3 circle in the z = 0 plane: nowhere near the unit sphere,
    // so it is not a seam of the surface at all. The opposed pair still
    // passes: the check consults periodicity and direction only.
    let seam_v = topo.add_vertex(p3(3.0, 0.0, 0.0));
    let seam = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 3.0).unwrap(),
            ),
            seam_v,
            seam_v,
        )
        .unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}
