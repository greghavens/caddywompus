//! Whole nests of plain shapes.

use super::run::{
    Remnant, ShapeNest, ShapePart, ShapeSettings, ShapeSheet, SheetChoice, nest_shapes,
};
use super::shape::ShapeSegment;

/// The closed outline through `points`.
fn outline(points: &[(f64, f64)]) -> Vec<ShapeSegment> {
    (0..points.len())
        .map(|k| ShapeSegment::Line {
            from: points[k],
            to: points[(k + 1) % points.len()],
        })
        .collect()
}

/// A rectangle of `w` by `h` with its low corner at (`x`, `y`).
fn rect(x: f64, y: f64, w: f64, h: f64) -> Vec<ShapeSegment> {
    outline(&[(x + w, y), (x, y), (x, y + h), (x + w, y + h)])
}

fn ell() -> Vec<ShapeSegment> {
    outline(&[
        (80.0, 0.0),
        (0.0, 0.0),
        (0.0, 70.0),
        (30.0, 70.0),
        (30.0, 30.0),
        (80.0, 30.0),
    ])
}

fn part(contours: Vec<Vec<ShapeSegment>>, quantity: i32) -> ShapePart {
    ShapePart {
        contours,
        quantity,
        turn: 0.0,
        may_turn: [true; 3],
        priority: 0,
    }
}

fn sheet(length: f64, width: f64, quantity: i32) -> ShapeSheet {
    ShapeSheet {
        length,
        width,
        quantity,
        cost: 0.0,
        trims: [0.0; 4],
        roll: false,
        contours: Vec::new(),
    }
}

fn settings(separation: f64, frame: f64, corner: i32) -> ShapeSettings {
    ShapeSettings {
        separation,
        frame,
        thickness: 1.0,
        grain_turns: [false; 3],
        grain: None,
        choice: SheetChoice::AsListed,
        corner,
        desired_yield: 0.0,
        remnant: Remnant::default(),
        stack: 1,
        run_time: (0, 3600),
    }
}

/// The parts of a nest as (part, x, y), sorted.
fn places(nest: &ShapeNest) -> Vec<(usize, i64, i64)> {
    let mut out: Vec<_> = nest
        .parts
        .iter()
        .map(|p| {
            assert!(p.turn.abs() < 1e-6 && !p.mirrored);
            let round = |v: f64| {
                assert!((v - v.round()).abs() < 2e-3, "{v}");
                v.round() as i64
            };
            (p.part, round(p.x), round(p.y))
        })
        .collect();
    out.sort_unstable();
    out
}

#[test]
fn rectangles_and_ells_fill_a_sheet_and_start_another() {
    let parts = [
        part(vec![rect(0.0, 0.0, 100.0, 50.0)], 5),
        part(vec![ell()], 4),
    ];
    let nests = nest_shapes(&parts, &[sheet(300.0, 200.0, 999)], &settings(5.0, 2.0, 0)).unwrap();
    assert_eq!(nests.len(), 2);
    assert!(nests.iter().all(|n| n.sheet == 0 && n.copies == 1));
    assert_eq!(
        places(&nests[0]),
        [
            (0, 87, 7),
            (0, 87, 62),
            (0, 87, 117),
            (0, 192, 2),
            (0, 192, 57),
            (1, 2, 2),
            (1, 2, 77),
            (1, 192, 112),
        ]
    );
    assert_eq!(places(&nests[1]), [(1, 2, 2)]);
}

#[test]
fn small_parts_go_into_the_holes_of_large_ones() {
    let ring = vec![rect(0.0, 0.0, 100.0, 100.0), rect(15.0, 15.0, 70.0, 70.0)];
    let parts = [
        part(ring, 2),
        part(vec![rect(0.0, 0.0, 30.0, 20.0)], 6),
        part(vec![ell()], 2),
    ];
    let nests = nest_shapes(&parts, &[sheet(260.0, 160.0, 999)], &settings(4.0, 3.0, 1)).unwrap();
    assert_eq!(nests.len(), 2);
    assert_eq!(
        places(&nests[0]),
        [
            (0, 53, 57),
            (0, 157, 53),
            (1, 104, 76),
            (1, 104, 118),
            (1, 123, 33),
            (1, 157, 29),
            (1, 208, 72),
            (1, 208, 114),
            (2, 19, 23),
        ]
    );
    assert_eq!(places(&nests[1]), [(2, 177, 87)]);
}

#[test]
fn parts_that_find_no_sheet_are_left_out() {
    let parts = [
        part(vec![rect(0.0, 0.0, 100.0, 50.0)], 3),
        part(vec![rect(0.0, 0.0, 400.0, 50.0)], 1),
    ];
    let nests = nest_shapes(&parts, &[sheet(120.0, 60.0, 2)], &settings(5.0, 2.0, 3)).unwrap();
    let placed: Vec<_> = nests
        .iter()
        .flat_map(|n| &n.parts)
        .map(|p| p.part)
        .collect();
    let copies: i32 = nests.iter().map(|n| n.copies).sum();
    assert_eq!(copies, 2);
    assert!(placed.iter().all(|&p| p == 0));
}
