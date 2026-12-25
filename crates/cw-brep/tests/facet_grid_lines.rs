//! Laying a face's grid lines across it: the boundary split on the grid, then each
//! direction's lines drawn between the points where the boundary falls and rises through
//! them, cut a rectangle into its full grid of cells.

use cw_brep::facet::Refinement;
use cw_brep::facet::boundary::WorkingFace;
use cw_brep::facet::grid::{Direction, Ladder};
use cw_brep::facet::grid_lines::build_grids;
use cw_brep::facet::grid_split::{GridLadder, split_on_grid};
use cw_brep::facet::mesh::BIT25;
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

/// The inside loops' sizes, in the order the faceter collects them.
fn loop_sizes(wf: &mut WorkingFace<'_>) -> Vec<usize> {
    wf.mesh
        .loops()
        .into_iter()
        .map(|l| wf.mesh.ring(l).len())
        .collect()
}

/// A rectangle `w` × `h` on an `nu` × `nv` grid, split on its grid and with the lines laid.
fn gridded(s: &Surface, w: f64, h: f64, nu: i32, nv: i32, single_node: bool) -> WorkingFace<'_> {
    let mut wf = face(s, &[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]);
    let grid = [
        equal(Direction::U, nu, 0.0, w),
        equal(Direction::V, nv, 0.0, h),
    ];
    split_on_grid(&mut wf, &grid, !single_node);
    build_grids(&mut wf, &grid, false, single_node);
    wf
}

/// The box's 4 × 3 face on its 15 × 12 render grid comes out as 180 four-sided cells,
/// each line drawn as one edge per cell side.
#[test]
fn rectangle_gets_its_full_grid() {
    let s = plane();
    let mut wf = gridded(&s, 4.0, 3.0, 15, 12, true);
    let sizes = loop_sizes(&mut wf);
    assert_eq!(sizes.len(), 180);
    assert!(sizes.iter().all(|&n| n == 4), "{sizes:?}");
    // 14 u lines across 12 rows and 11 v lines across 15 columns, two uses an edge.
    let laid = wf.mesh.uses.iter().filter(|u| u.has(BIT25)).count();
    assert_eq!(laid, 2 * (14 * 12 + 11 * 15));
}

/// Every face of the 4 × 3 × 2 box gets its full render grid: 1,584 triangles in all,
/// two to a cell.
#[test]
fn box_faces_get_their_full_grids() {
    let s = plane();
    let mut cells = 0;
    for (w, h, nu, nv) in [(4.0, 3.0, 15, 12), (4.0, 2.0, 15, 8), (3.0, 2.0, 12, 8)] {
        let mut wf = gridded(&s, w, h, nu, nv, true);
        let sizes = loop_sizes(&mut wf);
        assert!(sizes.iter().all(|&n| n == 4), "{w} × {h}: {sizes:?}");
        assert_eq!(sizes.len() as i32, nu * nv, "{w} × {h}");
        cells += 2 * sizes.len();
    }
    assert_eq!(2 * cells, 1584);
}

/// The second direction always splits the strips' sides the first direction drew (the
/// single-node flag only decides whether it also splits boundary edges), so the face
/// gets the same full grid without the flag, as the render meshes it.
#[test]
fn without_single_node_the_face_still_gets_its_full_grid() {
    let s = plane();
    let mut wf = gridded(&s, 4.0, 3.0, 15, 12, false);
    let sizes = loop_sizes(&mut wf);
    assert_eq!(sizes.len(), 180, "{sizes:?}");
    assert!(sizes.iter().all(|&n| n == 4), "{sizes:?}");
}

/// The grid points of every loop, in units of `step`.
fn grid_points(wf: &mut WorkingFace<'_>, step: f64) -> std::collections::BTreeSet<(i32, i32)> {
    let mut have = std::collections::BTreeSet::new();
    for l in wf.mesh.loops() {
        for u in wf.mesh.ring(l) {
            let p = wf.mesh.get(u).uv;
            have.insert(((p.x / step).round() as i32, (p.y / step).round() as i32));
        }
    }
    have
}

/// An L-shaped face: a 4 × 4 square less its upper right quarter, on the 14 × 14 render
/// grid of an L-shaped body 2 high, so a line of each direction runs through the inside
/// corner. With the lines of constant v laid first the face gets all 147 cells. With the
/// lines of constant u first, the half of the corner's u line below the corner is never
/// drawn: the falling run from the far end of the corner's upper edge has no point it
/// may cross at there (the loop turns counterclockwise at that end), and its empty
/// crossing shifts the pairing, so the six grid points on that half line are never made.
/// The recorded render mesh of such a body shows both: its top face has all 176 grid
/// points (294 triangles); its bottom face, the same L mirrored, has 170, with the six
/// on the mirrored half line missing (282 triangles).
#[test]
fn l_shape_drops_the_half_line_below_its_inside_corner() {
    let s = plane();
    let corners = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (2.0, 2.0),
        (2.0, 4.0),
        (0.0, 4.0),
    ];
    let u = equal(Direction::U, 14, 0.0, 4.0);
    let v = equal(Direction::V, 14, 0.0, 4.0);
    let step = 4.0 / 14.0;

    let mut wf = face(&s, &corners);
    let grid = [v.clone(), u.clone()];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    let sizes = loop_sizes(&mut wf);
    assert_eq!(sizes.len(), 147);
    assert!(sizes.iter().all(|&n| n == 4));
    assert_eq!(grid_points(&mut wf, step).len(), 176);

    let mut wf = face(&s, &corners);
    let grid = [u, v];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    let mut sizes = loop_sizes(&mut wf);
    sizes.sort_unstable();
    assert_eq!(sizes.len(), 140);
    assert_eq!(sizes[138..], [5, 5]);
    assert_eq!(sizes.iter().map(|n| n - 2).sum::<usize>(), 282);
    let have = grid_points(&mut wf, step);
    assert_eq!(have.len(), 170);
    let missing: Vec<(i32, i32)> = (0..=14)
        .flat_map(|i| (0..=14).map(move |j| (i, j)))
        .filter(|&(i, j)| (i <= 7 || j <= 7) && !have.contains(&(i, j)))
        .collect();
    assert_eq!(missing, (1..=6).map(|j| (7, j)).collect::<Vec<_>>());
}

/// The render meshes the L without the single-node flag: the boundary is split by the
/// boundary update and only the inside edges by the grid building. The L comes out the
/// same: all 176 grid points with the lines of constant v first, 170 with the lines of
/// constant u first, as the recorded render mesh's two faces have.
#[test]
fn l_shape_comes_out_the_same_with_the_render_flags() {
    let s = plane();
    let corners = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (2.0, 2.0),
        (2.0, 4.0),
        (0.0, 4.0),
    ];
    let u = equal(Direction::U, 14, 0.0, 4.0);
    let v = equal(Direction::V, 14, 0.0, 4.0);
    let step = 4.0 / 14.0;
    let mut got = Vec::new();
    for grid in [[v.clone(), u.clone()], [u.clone(), v.clone()]] {
        let mut wf = face(&s, &corners);
        split_on_grid(&mut wf, &grid, true);
        build_grids(&mut wf, &grid, false, false);
        let sizes = loop_sizes(&mut wf);
        let triangles: usize = sizes.iter().map(|n| n - 2).sum();
        got.push((sizes.len(), triangles, grid_points(&mut wf, step).len()));
    }
    assert_eq!(got, [(147, 294, 176), (140, 282, 170)]);
}
