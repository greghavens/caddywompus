//! Inner (hole) loops of a planar face: winding direction and containment.

mod common;

use common::{p3, plate_with_hole};
use cw_math::Point3;
use cw_topology::{TopologyError, validity};

/// A hole wound the same way as the outer loop (counter-clockwise): the
/// inner and outer loops must wind in opposite directions.
fn same_winding() -> Vec<[Point3; 2]> {
    vec![
        [p3(1.0, 1.0, 0.0), p3(2.0, 1.0, 0.0)],
        [p3(2.0, 1.0, 0.0), p3(2.0, 2.0, 0.0)],
        [p3(2.0, 2.0, 0.0), p3(1.0, 2.0, 0.0)],
        [p3(1.0, 2.0, 0.0), p3(1.0, 1.0, 0.0)],
    ]
}

/// A hole wound clockwise but sitting outside the outer loop.
fn outside() -> Vec<[Point3; 2]> {
    vec![
        [p3(5.0, 5.0, 0.0), p3(5.0, 6.0, 0.0)],
        [p3(5.0, 6.0, 0.0), p3(6.0, 6.0, 0.0)],
        [p3(6.0, 6.0, 0.0), p3(6.0, 5.0, 0.0)],
        [p3(6.0, 5.0, 0.0), p3(5.0, 5.0, 0.0)],
    ]
}

/// A hole straddling the outer boundary: segments cross the outer loop and
/// vertices sit outside it (touching loops are rejected too).
fn straddling() -> Vec<[Point3; 2]> {
    vec![
        [p3(3.0, 3.0, 0.0), p3(5.0, 3.0, 0.0)],
        [p3(5.0, 3.0, 0.0), p3(5.0, 5.0, 0.0)],
        [p3(5.0, 5.0, 0.0), p3(3.0, 5.0, 0.0)],
        [p3(3.0, 5.0, 0.0), p3(3.0, 3.0, 0.0)],
    ]
}

#[test]
fn hole_inside_with_opposite_winding_is_valid() {
    // clockwise hole inside the counter-clockwise outer square
    let inside = vec![
        [p3(1.0, 1.0, 0.0), p3(1.0, 2.0, 0.0)],
        [p3(1.0, 2.0, 0.0), p3(2.0, 2.0, 0.0)],
        [p3(2.0, 2.0, 0.0), p3(2.0, 1.0, 0.0)],
        [p3(2.0, 1.0, 0.0), p3(1.0, 1.0, 0.0)],
    ];
    let (topo, _, inner) = plate_with_hole(&inside);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(inner.index(), 1);
}

#[test]
fn same_winding_hole_is_rejected() {
    let (topo, _, inner) = plate_with_hole(&same_winding());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InconsistentOrientation {
            index: inner.index()
        }),
        "{problems:?}"
    );
}

#[test]
fn outside_hole_is_rejected() {
    let (topo, outer, inner) = plate_with_hole(&outside());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: inner.index(),
            outer: outer.index(),
        }),
        "{problems:?}"
    );
}

#[test]
fn touching_hole_is_rejected() {
    let (topo, outer, inner) = plate_with_hole(&straddling());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::InnerLoopOutsideOuter {
            inner: inner.index(),
            outer: outer.index(),
        }),
        "{problems:?}"
    );
}
