//! Loops with many edges: the checks scale with the boundary's size, not
//! its square.

mod common;

use common::{line, p3, unit_z_plane};
use cw_topology::{Topology, loops, validity};

/// A planar sheet face bounded by the given points joined in order by line
/// edges.
fn polygon_face(points: &[cw_math::Point3]) -> (Topology, cw_topology::LoopId) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let vertices: Vec<_> = points.iter().map(|&p| topo.add_vertex(p)).collect();
    let n = vertices.len();
    for i in 0..n {
        let (a, b) = (vertices[i], vertices[(i + 1) % n]);
        let edge = topo
            .add_edge(line(points[i], points[(i + 1) % n]), a, b)
            .unwrap();
        topo.add_coedge(edge, loop_id, true).unwrap();
    }
    (topo, loop_id)
}

/// The corners of a regular polygon of `n` sides on the unit circle,
/// anticlockwise.
fn regular(n: usize) -> Vec<cw_math::Point3> {
    (0..n)
        .map(|i| {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            p3(t.cos(), t.sin(), 0.0)
        })
        .collect()
}

#[test]
fn a_planar_face_with_twenty_thousand_edges_checks_quickly() {
    let (topo, loop_id) = polygon_face(&regular(20_000));
    let start = std::time::Instant::now();
    let problems = validity::check(&topo);
    let elapsed = start.elapsed();
    assert!(
        problems.is_empty(),
        "{:?}",
        &problems[..problems.len().min(4)]
    );
    assert_eq!(
        loops::loop_type(&topo, loop_id),
        cw_topology::LoopType::Outer
    );
    // Comparing every pair of the 20 000 segments takes minutes in a debug
    // build; the sweep compares only neighbours.
    assert!(elapsed.as_secs() < 30, "the check took {elapsed:?}");
}
