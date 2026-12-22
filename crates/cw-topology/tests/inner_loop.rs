//! Inner (hole) loops of a planar face: containment and simplicity. The
//! winding direction is not a rule in this crate — a hole's orientation follows
//! from the face and only containment is validated — so a hole wound like its
//! outer loop is valid (see `UNCERTAIN.md` item 2).

mod common;

use common::{p3, plate_with_hole};
use cw_math::Point3;
use cw_topology::{TopologyError, validity};

/// A hole wound the same way as the outer loop (counter-clockwise): valid,
/// because winding is not part of the containment rule.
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
fn same_winding_hole_is_valid() {
    // A counter-clockwise hole inside the counter-clockwise outer square:
    // winding is not a rule, containment is.
    let (topo, _, inner) = plate_with_hole(&same_winding());
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(inner.index(), 1);
}

/// A circular hole approximated by chord segments (the draft's M8 fixture):
/// four chords of a unit circle centred in the plate, wound counter-
/// clockwise like the outer loop. The old chord-based check leaked outside
/// and the winding rule rejected it; both must stay silent.
#[test]
fn chord_circle_hole_stays_inside_face() {
    let hole = vec![
        [p3(3.0, 2.0, 0.0), p3(2.0, 3.0, 0.0)],
        [p3(2.0, 3.0, 0.0), p3(1.0, 2.0, 0.0)],
        [p3(1.0, 2.0, 0.0), p3(2.0, 1.0, 0.0)],
        [p3(2.0, 1.0, 0.0), p3(3.0, 2.0, 0.0)],
    ];
    let (topo, _, inner) = plate_with_hole(&hole);
    let problems = validity::check(&topo);
    assert!(
        problems.is_empty(),
        "planar face with a chord-approximated circular hole must be valid: {problems:?}"
    );
    assert_eq!(inner.index(), 1);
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
