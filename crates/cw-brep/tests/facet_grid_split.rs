//! Splitting a face's boundary where its grid lines cross it: each rising or falling
//! stretch of a loop gets a point on every line it crosses, lines next to an edge's
//! ends are passed over, and a clockwise boundary is left alone.

use cw_brep::facet::Refinement;
use cw_brep::facet::boundary::WorkingFace;
use cw_brep::facet::grid::{Direction, Ladder, UvBox};
use cw_brep::facet::grid_split::{GridLadder, split_on_grid, update_boundary};
use cw_geom::{Plane, Surface};
use cw_math::{Point2, Point3, Vector3};

fn plane() -> Surface {
    Surface::Plane(Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::Z).expect("plane"))
}

/// A face whose boundary is one ring through `corners`, in order.
fn face<'a>(s: &'a Surface, corners: &[(f64, f64)]) -> WorkingFace<'a> {
    let mut wf = WorkingFace::new(s, false, Refinement::default());
    let mut cur = None;
    for &(u, v) in corners {
        let (a, _) = wf.mesh.add_edge(&mut cur);
        wf.mesh.get_mut(a).set_uv(Point2::new(u, v));
        cur = Some(a);
    }
    wf
}

/// The ring from the first use, as parameter pairs.
fn ring(wf: &WorkingFace<'_>) -> Vec<(f64, f64)> {
    wf.mesh
        .ring(0)
        .into_iter()
        .map(|u| {
            let p = wf.mesh.get(u).uv;
            (p.x, p.y)
        })
        .collect()
}

fn equal(direction: Direction, n: i32, lo: f64, hi: f64) -> GridLadder {
    GridLadder::equal(
        direction,
        Ladder {
            n,
            lo,
            hi,
            spacing: (hi - lo) / f64::from(n),
        },
    )
}

/// A unit square on a 4 × 4 grid: the v lines split the right side going up and the left
/// side going down, then the u lines the bottom going right and the top going left.
#[test]
fn square_gets_a_point_on_every_interior_line() {
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
    let grid = [
        equal(Direction::V, 4, 0.0, 1.0),
        equal(Direction::U, 4, 0.0, 1.0),
    ];
    split_on_grid(&mut wf, &grid, true);
    assert_eq!(
        ring(&wf),
        vec![
            (0.0, 0.0),
            (0.25, 0.0),
            (0.5, 0.0),
            (0.75, 0.0),
            (1.0, 0.0),
            (1.0, 0.25),
            (1.0, 0.5),
            (1.0, 0.75),
            (1.0, 1.0),
            (0.75, 1.0),
            (0.5, 1.0),
            (0.25, 1.0),
            (0.0, 1.0),
            (0.0, 0.75),
            (0.0, 0.5),
            (0.0, 0.25),
        ]
    );
    assert_eq!(wf.split_count, 12);
}

/// A line passing within a hundredth of the spacing of an edge's end is not split there:
/// the right side ends at v = 0.501, next to the line at 0.5.
#[test]
fn lines_next_to_an_end_are_passed_over() {
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 0.501), (0.0, 0.501)]);
    split_on_grid(&mut wf, &[equal(Direction::V, 4, 0.0, 1.0)], true);
    assert_eq!(
        ring(&wf),
        vec![
            (0.0, 0.0),
            (1.0, 0.0),
            (1.0, 0.25),
            (1.0, 0.501),
            (0.0, 0.501),
            (0.0, 0.25),
        ]
    );
}

/// Listed lines (a spline face's grid) split at the listed values only.
#[test]
fn listed_lines_split_at_their_values() {
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
    let b = UvBox {
        empty: false,
        u0: 0.0,
        v0: 0.0,
        u1: 1.0,
        v1: 1.0,
    };
    let g = GridLadder::listed(Direction::U, vec![0.0, 0.1, 0.7, 1.0], &b);
    split_on_grid(&mut wf, &[g], true);
    assert_eq!(
        ring(&wf),
        vec![
            (0.0, 0.0),
            (0.1, 0.0),
            (0.7, 0.0),
            (1.0, 0.0),
            (1.0, 1.0),
            (0.7, 1.0),
            // Interpolated from the point just made at 0.7.
            (0.099_999_999_999_999_98, 1.0),
            (0.0, 1.0),
        ]
    );
}

/// A clockwise boundary encloses a negative area: nothing is split.
#[test]
fn clockwise_boundary_is_left_alone() {
    let s = plane();
    let corners = [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 0.0)];
    let mut wf = face(&s, &corners);
    split_on_grid(&mut wf, &[equal(Direction::V, 4, 0.0, 1.0)], true);
    assert_eq!(ring(&wf), corners.to_vec());
}

/// A plane face whose refinement sets no edge length, fewest lines or grid aspect gets no
/// split when it grids to its edges; without a grid mode nothing happens at all.
#[test]
fn plain_plane_face_is_not_split() {
    let s = plane();
    let grid = [equal(Direction::V, 4, 0.0, 1.0)];
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];

    let mut wf = face(&s, &corners);
    wf.needs_grid = true;
    update_boundary(&mut wf, &grid, true);
    assert_eq!(ring(&wf), corners.to_vec());

    let mut wf = face(&s, &corners);
    wf.refinement.set_grid_mode(0);
    update_boundary(&mut wf, &grid, true);
    assert_eq!(ring(&wf), corners.to_vec());

    let mut wf = face(&s, &corners);
    wf.needs_grid = true;
    wf.refinement.set_max_edge_length(0.5);
    update_boundary(&mut wf, &grid, true);
    assert_eq!(ring(&wf).len(), 10);
}
