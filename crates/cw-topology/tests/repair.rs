//! Regression tests for the repairs: `reverse_loop` reverses the cyclic
//! order from the same first co-edge together with the directions and the
//! parameter-space curves (so the chain stays closed and the next/previous
//! links swap), twice is the identity, and a malformed loop's membership
//! cannot flip a foreign co-edge or flip a duplicate twice. `weld_vertices`
//! merges strictly within its search distance, keeps shells and wires apart
//! and collapses an edge joining two merged vertices.

mod common;

use common::{line, p3, parts_from, unit_z_plane};
use cw_geom::{Curve2D, Line2D};
use cw_math::Point2;
use cw_math::eval::CurveEvaluator;
use cw_topology::{
    CoEdgeId, LoopId, Topology, TopologyError, WireOwner, repair, traversal, validity,
};

/// A triangular loop over three distinct edges, all co-edges forward, plus
/// the three co-edge ids.
fn triangle(topo: &mut Topology) -> (LoopId, CoEdgeId, CoEdgeId, CoEdgeId) {
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(1.0, 1.0, 0.0));
    let e01 = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), v0, v1)
        .unwrap();
    let e12 = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)), v1, v2)
        .unwrap();
    let e20 = topo
        .add_edge(line(p3(1.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), v2, v0)
        .unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let c01 = topo.add_coedge(e01, loop_id, true).unwrap();
    let c12 = topo.add_coedge(e12, loop_id, true).unwrap();
    let c20 = topo.add_coedge(e20, loop_id, true).unwrap();
    (loop_id, c01, c12, c20)
}

#[test]
fn reverse_loop_reverses_order_and_flips_directions() {
    let mut topo = Topology::new();
    let (loop_id, c01, c12, c20) = triangle(&mut topo);

    // The forward chain before the repair.
    assert_eq!(traversal::coedge_next(&topo, c01), Some(c12));
    assert_eq!(traversal::coedge_previous(&topo, c01), Some(c20));

    repair::reverse_loop(&mut topo, loop_id);

    // Every co-edge flipped, and the cyclic order reversed from the same
    // first co-edge.
    assert!(!topo.coedge(c01).unwrap().forward);
    assert!(!topo.coedge(c12).unwrap().forward);
    assert!(!topo.coedge(c20).unwrap().forward);
    let order: Vec<u32> = topo
        .loop_(loop_id)
        .unwrap()
        .coedges
        .iter()
        .map(|c| c.index())
        .collect();
    assert_eq!(order, vec![c01.index(), c20.index(), c12.index()]);

    // Chaining preserved and the links swapped: the new next of a co-edge is
    // its old previous, and every co-edge still resolves both ways.
    assert_eq!(traversal::coedge_next(&topo, c01), Some(c20));
    assert_eq!(traversal::coedge_previous(&topo, c01), Some(c12));
    for &coedge in &[c01, c12, c20] {
        assert!(traversal::coedge_next(&topo, coedge).is_some());
        assert!(traversal::coedge_previous(&topo, coedge).is_some());
    }
}

#[test]
fn reverse_loop_twice_is_identity() {
    let mut topo = Topology::new();
    let (loop_id, c01, c12, c20) = triangle(&mut topo);
    let before: Vec<bool> = topo.parts().coedges.iter().map(|c| c.forward).collect();

    repair::reverse_loop(&mut topo, loop_id);
    repair::reverse_loop(&mut topo, loop_id);

    let order: Vec<u32> = topo
        .loop_(loop_id)
        .unwrap()
        .coedges
        .iter()
        .map(|c| c.index())
        .collect();
    assert_eq!(order, vec![c01.index(), c12.index(), c20.index()]);
    for (index, coedge) in topo.parts().coedges.iter().enumerate() {
        assert_eq!(coedge.forward, before[index]);
    }
}

#[test]
fn foreign_and_duplicate_memberships_are_not_flipped() {
    // Stored parts: loop 0 lists co-edge 0 twice and co-edge 1, which belongs
    // to loop 1. Reversing loop 0 must flip co-edge 0 exactly once and leave
    // the foreign co-edge 1 untouched.
    let parts = parts_from(
        &[],
        &[],
        &[(0, 0, true), (0, 1, true)],
        &[(0, vec![0, 0, 1]), (1, vec![1])],
        &[],
        &[],
        &[],
        &[],
    );
    let mut topo = Topology::from_parts(parts);

    repair::reverse_loop(&mut topo, LoopId::new(0));

    assert!(!topo.coedge(CoEdgeId::new(0)).unwrap().forward);
    assert!(
        topo.coedge(CoEdgeId::new(1)).unwrap().forward,
        "a co-edge belonging to another loop must not be flipped"
    );
    let order: Vec<u32> = topo
        .loop_(LoopId::new(0))
        .unwrap()
        .coedges
        .iter()
        .map(|c| c.index())
        .collect();
    assert_eq!(
        order,
        vec![0],
        "the duplicate flips once, the foreign entry drops"
    );
}

/// A square loop whose closing edge uses duplicate vertices at the same
/// points as the first edge's corners: distinct IDs at a junction break the
/// chain even though the coordinates coincide. Each co-edge ending where its
/// successor does not start is reported, and so is each pair of coincident
/// vertices.
#[test]
fn duplicate_corner_vertices_break_the_chain() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let va = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let vb = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let vc = topo.add_vertex(p3(1.0, 1.0, 0.0));
    let vd = topo.add_vertex(p3(0.0, 1.0, 0.0));
    // Duplicate vertices at the same points.
    let va2 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let vd2 = topo.add_vertex(p3(0.0, 1.0, 0.0));
    let e_ab = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), va, vb)
        .unwrap();
    let e_bc = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)), vb, vc)
        .unwrap();
    let e_cd = topo
        .add_edge(line(p3(1.0, 1.0, 0.0), p3(0.0, 1.0, 0.0)), vc, vd)
        .unwrap();
    // The closing edge uses the DUPLICATE vertices at the same points.
    let e_da = topo
        .add_edge(line(p3(0.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), vd2, va2)
        .unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(e_ab, loop_id, true).unwrap();
    topo.add_coedge(e_bc, loop_id, true).unwrap();
    topo.add_coedge(e_cd, loop_id, true).unwrap();
    topo.add_coedge(e_da, loop_id, true).unwrap();

    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![
            TopologyError::BrokenCoedgeStructure { index: 2 },
            TopologyError::BrokenCoedgeStructure { index: 3 },
            TopologyError::DuplicateVertices {
                first: va.index(),
                second: va2.index()
            },
            TopologyError::DuplicateVertices {
                first: vd.index(),
                second: vd2.index()
            },
        ]
    );
}

/// Welding groups around a seed only. At 0, 0.9t and 1.8t with tolerance
/// (and cap) t, the last point is close to the middle point but not to the
/// seed at 0, so it is not merged: chaining through the middle point would
/// move the endpoint 1.8t, farther than the tolerance.
#[test]
fn weld_vertices_never_moves_an_endpoint_further_than_the_tolerance() {
    let tolerance = 1.0_f64;
    let mut topo = Topology::new();
    let v0 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(0.9, 0.0, 0.0));
    let v2 = topo.add_vertex(p3(1.8, 0.0, 0.0));
    topo.add_edge(line(p3(0.0, 0.0, 0.0), p3(0.9, 0.0, 0.0)), v0, v1)
        .unwrap();
    topo.add_edge(line(p3(0.0, 0.0, 0.0), p3(1.8, 0.0, 0.0)), v0, v2)
        .unwrap();

    let welded = repair::weld_vertices(&topo, tolerance, Some(tolerance));

    // v1 welds into v0, and the edge joining them collapses; v2 is farther
    // than the tolerance from v0 and stays its own vertex.
    assert_eq!(welded.parts().vertices.len(), 2);
    assert_eq!(welded.parts().edges.len(), 1);
    assert_eq!(welded.parts().edges[0].start.index(), 0);
    // The endpoint anchored at v2 did not move farther than the tolerance.
    let end = usize::try_from(welded.parts().edges[0].end.index()).unwrap();
    assert!(
        welded.parts().vertices[end]
            .point
            .is_equal_to_by_tolerance(p3(1.8, 0.0, 0.0), tolerance),
        "endpoint moved farther than the weld tolerance: {:?}",
        welded.parts().vertices[end].point
    );
}

/// After welding the duplicate corners, the same topology chains and the
/// edge endpoints point at the surviving vertices.
#[test]
fn weld_vertices_merges_duplicate_corners() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let va = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let vb = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let vc = topo.add_vertex(p3(1.0, 1.0, 0.0));
    let vd = topo.add_vertex(p3(0.0, 1.0, 0.0));
    let va2 = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let vd2 = topo.add_vertex(p3(0.0, 1.0, 0.0));
    let e_ab = topo
        .add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), va, vb)
        .unwrap();
    let e_bc = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)), vb, vc)
        .unwrap();
    let e_cd = topo
        .add_edge(line(p3(1.0, 1.0, 0.0), p3(0.0, 1.0, 0.0)), vc, vd)
        .unwrap();
    let e_da = topo
        .add_edge(line(p3(0.0, 1.0, 0.0), p3(0.0, 0.0, 0.0)), vd2, va2)
        .unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(e_ab, loop_id, true).unwrap();
    topo.add_coedge(e_bc, loop_id, true).unwrap();
    topo.add_coedge(e_cd, loop_id, true).unwrap();
    topo.add_coedge(e_da, loop_id, true).unwrap();

    let welded = repair::weld_vertices(&topo, 1e-9, None);

    // The duplicates are gone and the closing edge now ends where the first
    // edge starts.
    assert_eq!(welded.parts().vertices.len(), 4);
    assert_eq!(welded.parts().edges[3].start, vd);
    assert_eq!(welded.parts().edges[3].end, va);
    let problems = validity::check(&welded);
    assert!(
        !problems.contains(&TopologyError::BrokenCoedgeStructure {
            index: loop_id.index()
        }),
        "the welded topology must chain: {problems:?}"
    );
}

#[test]
fn reverse_loop_reverses_parameter_space_curves() {
    // c01's curve runs (0,0) to (1,0) over [0, 1]; reversed, it runs (1,0)
    // to (0,0) over [-1, 0].
    let mut topo = Topology::new();
    let (loop_id, c01, _, _) = triangle(&mut topo);
    let pcurve =
        Curve2D::Line(Line2D::create(Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)).unwrap());
    topo.parts_mut().coedges[c01.index() as usize].pcurve = Some(pcurve);
    repair::reverse_loop(&mut topo, loop_id);
    let reversed = topo.coedge(c01).unwrap().pcurve.clone().unwrap();
    let range = reversed.parameter_range();
    assert!(
        (range.start + 1.0).abs() < 1e-12 && range.end.abs() < 1e-12,
        "{range:?}"
    );
    let start = reversed.point_at(range.start).unwrap();
    let end = reversed.point_at(range.end).unwrap();
    assert!(
        start.distance_to(Point2::new(1.0, 0.0)) < 1e-12,
        "{start:?}"
    );
    assert!(end.distance_to(Point2::new(0.0, 0.0)) < 1e-12, "{end:?}");
}

#[test]
fn flip_coedge_changes_only_the_sense() {
    let mut topo = Topology::new();
    let (loop_id, c01, _, _) = triangle(&mut topo);
    let pcurve =
        Curve2D::Line(Line2D::create(Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)).unwrap());
    topo.parts_mut().coedges[c01.index() as usize].pcurve = Some(pcurve.clone());
    let order = topo.loop_(loop_id).unwrap().coedges.clone();
    let edge = topo.coedge(c01).unwrap().edge;
    let edge_before = topo.edge(edge).unwrap().clone();
    repair::flip_coedge(&mut topo, c01);
    let c = topo.coedge(c01).unwrap();
    assert!(!c.forward);
    assert_eq!(c.pcurve, Some(pcurve));
    assert_eq!(topo.loop_(loop_id).unwrap().coedges, order);
    assert_eq!(topo.edge(edge).unwrap(), &edge_before);
}

/// Two free line edges, (0,0,0)–(1,0,0) and from `second` to (3,0,0).
fn two_segments(second: cw_math::Point3) -> Topology {
    let mut topo = Topology::new();
    let a = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let b = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let c = topo.add_vertex(second);
    let d = topo.add_vertex(p3(3.0, 0.0, 0.0));
    topo.add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), a, b)
        .unwrap();
    topo.add_edge(line(second, p3(3.0, 0.0, 0.0)), c, d)
        .unwrap();
    topo
}

#[test]
fn weld_is_strict() {
    // exactly the tolerance apart: kept apart
    let topo = two_segments(p3(1.05, 0.0, 0.0));
    let welded = repair::weld_vertices(&topo, 0.05, Some(0.05));
    assert_eq!(welded.parts().vertices.len(), 4);
    // the same point with a zero tolerance: kept apart
    let topo = two_segments(p3(1.0, 0.0, 0.0));
    assert_eq!(
        repair::weld_vertices(&topo, 0.0, None)
            .parts()
            .vertices
            .len(),
        4
    );
    // just inside: merged
    let topo = two_segments(p3(1.04, 0.0, 0.0));
    assert_eq!(
        repair::weld_vertices(&topo, 0.05, Some(0.05))
            .parts()
            .vertices
            .len(),
        3
    );
}

#[test]
fn weld_distance_is_limited() {
    // 0.5 apart with tolerance 1: without a cap the search stops at 0.1
    let topo = two_segments(p3(1.5, 0.0, 0.0));
    assert_eq!(
        repair::weld_vertices(&topo, 1.0, None)
            .parts()
            .vertices
            .len(),
        4
    );
    // a cap of 0.3 is below the distance
    assert_eq!(
        repair::weld_vertices(&topo, 1.0, Some(0.3))
            .parts()
            .vertices
            .len(),
        4
    );
    // a cap of 0.6 lets it merge
    assert_eq!(
        repair::weld_vertices(&topo, 1.0, Some(0.6))
            .parts()
            .vertices
            .len(),
        3
    );
}

#[test]
fn weld_keeps_shells_apart() {
    // two bodies with a triangle each, both with a corner at the origin
    let mut topo = Topology::new();
    for x in [1.0, -1.0] {
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, false).unwrap();
        let face = topo.add_face(unit_z_plane(), shell).unwrap();
        let l = topo.add_loop(face).unwrap();
        let pts = [p3(0.0, 0.0, 0.0), p3(x, 0.0, 0.0), p3(0.0, 1.0, 0.0)];
        let vs: Vec<_> = pts.iter().map(|&p| topo.add_vertex(p)).collect();
        for i in 0..3 {
            let j = (i + 1) % 3;
            let e = topo.add_edge(line(pts[i], pts[j]), vs[i], vs[j]).unwrap();
            topo.add_coedge(e, l, true).unwrap();
        }
    }
    let welded = repair::weld_vertices(&topo, 1e-9, None);
    assert_eq!(welded.parts().vertices.len(), 6);
}

#[test]
fn weld_keeps_separate_wires_apart() {
    // two wire bodies whose end vertices coincide at (1,0,0)
    let mut topo = Topology::new();
    for (a, b) in [(0.0, 1.0), (1.0, 2.0)] {
        let body = topo.add_body();
        let wire = topo.add_wire(WireOwner::Body(body)).unwrap();
        let va = topo.add_vertex(p3(a, 0.0, 0.0));
        let vb = topo.add_vertex(p3(b, 0.0, 0.0));
        let e = topo
            .add_edge(line(p3(a, 0.0, 0.0), p3(b, 0.0, 0.0)), va, vb)
            .unwrap();
        topo.add_wire_coedge(e, wire, true).unwrap();
    }
    let welded = repair::weld_vertices(&topo, 1e-9, None);
    assert_eq!(welded.parts().vertices.len(), 4);
}

#[test]
fn weld_collapses_an_edge_joining_merged_vertices() {
    // loop v0 -> v1 -> v1b -> v2 -> v0 with v1b 5e-4 from v1: the short
    // edge and its co-edge go, and the loop keeps three co-edges
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let l = topo.add_loop(face).unwrap();
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0005, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let vs: Vec<_> = pts.iter().map(|&p| topo.add_vertex(p)).collect();
    for i in 0..4 {
        let j = (i + 1) % 4;
        let e = topo.add_edge(line(pts[i], pts[j]), vs[i], vs[j]).unwrap();
        topo.add_coedge(e, l, true).unwrap();
    }
    let welded = repair::weld_vertices(&topo, 1e-3, None);
    assert_eq!(welded.parts().vertices.len(), 3);
    assert_eq!(welded.parts().edges.len(), 3);
    assert_eq!(welded.parts().coedges.len(), 3);
    assert_eq!(welded.loop_(l).unwrap().coedges.len(), 3);
    // the edge leaving the removed vertex now starts at the survivor
    assert_eq!(welded.parts().edges[1].start, vs[1]);
}

#[test]
fn weld_ignores_vertices_without_edges() {
    // a free vertex at the origin before a used one: the used one stays
    let mut topo = Topology::new();
    let free = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let used = topo.add_vertex(p3(0.0, 0.0, 0.0));
    let other = topo.add_vertex(p3(1.0, 0.0, 0.0));
    topo.add_edge(line(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)), used, other)
        .unwrap();
    let welded = repair::weld_vertices(&topo, 1e-9, None);
    assert_eq!(welded.parts().vertices.len(), 3);
    assert_eq!(welded.parts().edges[0].start, used);
    let _ = free;
}
