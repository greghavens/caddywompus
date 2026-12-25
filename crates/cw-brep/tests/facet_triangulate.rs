//! Triangulating a face's working mesh: each cell of a laid grid is cut from its lowest
//! corner, so a square cell gets the diagonal from its upper left to its lower right.

use cw_brep::facet::Refinement;
use cw_brep::facet::boundary::WorkingFace;
use cw_brep::facet::grid::{Direction, Ladder};
use cw_brep::facet::grid_lines::build_grids;
use cw_brep::facet::grid_split::{GridLadder, split_on_grid};
use cw_brep::facet::triangulate::{NoTopology, TriangulateError, triangulate};
use cw_geom::{Plane, Surface};
use cw_math::{Point2, Point3, Vector3};

fn plane() -> Surface {
    Surface::Plane(Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::Z).expect("plane"))
}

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

/// The loops as point lists, each starting at its lowest use id.
fn triangles(wf: &mut WorkingFace<'_>) -> Vec<Vec<(f64, f64)>> {
    wf.mesh
        .loops()
        .into_iter()
        .map(|l| {
            wf.mesh
                .ring(l)
                .into_iter()
                .map(|u| {
                    let p = wf.mesh.get(u).uv;
                    (p.x, p.y)
                })
                .collect()
        })
        .collect()
}

/// A unit square: one diagonal, from (0, 1) to (1, 0).
#[test]
fn square_is_cut_from_its_upper_left_to_its_lower_right() {
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
    let made = triangulate(&mut wf.mesh, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 1);
    let a = wf.mesh.get(made[0]).uv;
    let b = wf.mesh.get(wf.mesh.get(made[0]).next).uv;
    assert_eq!(((a.x, a.y), (b.x, b.y)), ((0.0, 1.0), (1.0, 0.0)));
    let t = triangles(&mut wf);
    assert_eq!(t.len(), 2);
    assert!(t.iter().all(|x| x.len() == 3));
}

/// A convex hexagon is fanned and zipped into four triangles.
#[test]
fn convex_polygon_becomes_n_minus_two_triangles() {
    let s = plane();
    let c = [
        (1.0, 0.0),
        (2.0, 0.5),
        (2.0, 1.5),
        (1.0, 2.0),
        (0.0, 1.5),
        (0.0, 0.5),
    ];
    let mut wf = face(&s, &c);
    let made = triangulate(&mut wf.mesh, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 3);
    let t = triangles(&mut wf);
    assert_eq!(t.len(), 4);
    assert!(t.iter().all(|x| x.len() == 3));
    let loops = wf.mesh.loops();
    assert!((wf.mesh.area(&loops) - 3.0).abs() < 1e-12);
}

/// A loop with two minima is not one monotone piece; it needs the sweep's
/// regularization, which is reported.
#[test]
fn two_minima_need_regularization() {
    let s = plane();
    let c = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
    let mut wf = face(&s, &c);
    let before = wf.mesh.uses.len();
    let r = triangulate(&mut wf.mesh, false, &NoTopology);
    assert!(matches!(r, Err(TriangulateError::NeedsRegularization(_))));
    assert_eq!(wf.mesh.uses.len(), before);
}

/// Every cell of the box's 4 × 3 face on its render grid becomes two triangles, each cut
/// from the cell's upper left to its lower right.
#[test]
fn gridded_face_becomes_two_triangles_a_cell() {
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let grid = [
        equal(Direction::U, 15, 0.0, 4.0),
        equal(Direction::V, 12, 0.0, 3.0),
    ];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    let made = triangulate(&mut wf.mesh, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 180);
    for &d in &made {
        let a = wf.mesh.get(d).uv;
        let b = wf.mesh.get(wf.mesh.get(d).next).uv;
        assert!(a.x < b.x && b.y < a.y, "{a:?} {b:?}");
    }
    let t = triangles(&mut wf);
    assert_eq!(t.len(), 360);
    assert!(t.iter().all(|x| x.len() == 3));
}

/// The flip pass keeps a square grid as triangulated (every cell is a tie) and flips a
/// quadrilateral's diagonal to the one whose worst triangle is better.
#[test]
fn flips_only_improve_the_worst_triangle() {
    use cw_brep::facet::flip::{aspect_ratios, flip_triangles};
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let grid = [
        equal(Direction::V, 12, 0.0, 3.0),
        equal(Direction::U, 15, 0.0, 4.0),
    ];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    triangulate(&mut wf.mesh, false, &NoTopology).expect("monotone");
    assert_eq!(flip_triangles(&mut wf.mesh, true, (1.0, 1.0), 0.0), 0);

    // A quadrilateral cut from its lowest corner's neighbours, (0, 1)–(3, 0).
    let c = [(0.0, 0.0), (3.0, 0.0), (2.0, 1.0), (0.0, 1.0)];
    let mut wf = face(&s, &c);
    let made = triangulate(&mut wf.mesh, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 1);
    let (before, after) = aspect_ratios(c[3], c[0], c[1], c[2]);
    let flips = flip_triangles(&mut wf.mesh, false, (1.0, 1.0), 0.0);
    assert_eq!(flips, u32::from(before + 1e-10 < after));
    assert!(before + 1e-10 < after, "{before} {after}");
    // Now the diagonal joins (0, 0) and (2, 1).
    let loops = wf.mesh.loops();
    let mut diag = false;
    for l in loops {
        for u in wf.mesh.ring(l) {
            let p = wf.mesh.get(u).uv;
            let q = wf.mesh.get(wf.mesh.get(u).next).uv;
            if (p.x, p.y, q.x, q.y) == (2.0, 1.0, 0.0, 0.0)
                || (p.x, p.y, q.x, q.y) == (0.0, 0.0, 2.0, 1.0)
            {
                diag = true;
            }
        }
    }
    assert!(diag);
}
