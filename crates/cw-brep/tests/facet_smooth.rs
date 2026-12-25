//! The faceter passes after triangulation: the loops near the boundary, the quad split
//! of loops triangulation left, and the two smoothings.

use cw_brep::facet::Refinement;
use cw_brep::facet::boundary::WorkingFace;
use cw_brep::facet::grid::{Direction, Ladder};
use cw_brep::facet::grid_lines::build_grids;
use cw_brep::facet::grid_split::{GridLadder, split_on_grid};
use cw_brep::facet::triangulate::{NoTopology, triangulate};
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

use cw_brep::facet::smooth::{
    SmoothSurface, is_interior, loops_near_boundary, smooth, smooth_near_boundary, split_quads,
};

/// The xy plane, its foot the point itself dropped onto z = 0.
struct Flat;

impl SmoothSurface for Flat {
    fn position(&self, uv: Point2) -> Point3 {
        Point3::new(uv.x, uv.y, 0.0)
    }
    fn foot(&self, p: Point3, _: Option<Point2>) -> Point3 {
        Point3::new(p.x, p.y, 0.0)
    }
    fn takes_guess(&self) -> bool {
        false
    }
}

/// The 4 x 3 face cut by a 15 x 12 grid, every cell its own loop.
fn gridded(s: &Surface) -> WorkingFace<'_> {
    let mut wf = face(s, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let grid = [
        equal(Direction::V, 12, 0.0, 3.0),
        equal(Direction::U, 15, 0.0, 4.0),
    ];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    wf
}

fn loop_sizes(wf: &mut WorkingFace<'_>) -> Vec<usize> {
    let loops = wf.mesh.loops();
    loops.into_iter().map(|l| wf.mesh.ring(l).len()).collect()
}

/// One ring of cells touches the boundary; two rings lie within two steps of it.
#[test]
fn loops_near_the_boundary_come_in_rings_of_cells() {
    let s = plane();
    let wf = gridded(&s);
    assert_eq!(loops_near_boundary(&wf.mesh, 1).len(), 2 * 15 + 2 * 12 - 4);
    assert_eq!(
        loops_near_boundary(&wf.mesh, 2).len(),
        2 * 15 + 2 * 12 - 4 + 2 * 13 + 2 * 10 - 4
    );
    assert_eq!(loops_near_boundary(&wf.mesh, 100).len(), 15 * 12);
}

/// Every cell is split in two; a square cell, a tie, along the diagonal not through its
/// first use.
#[test]
fn quads_split_into_two_triangles() {
    let s = plane();
    let mut wf = gridded(&s);
    let first: Vec<_> = {
        let loops = wf.mesh.loops();
        loops.into_iter().map(|l| (l, wf.mesh.get(l).uv)).collect()
    };
    split_quads(&mut wf.mesh);
    let sizes = loop_sizes(&mut wf);
    assert_eq!(sizes.len(), 2 * 15 * 12);
    assert!(sizes.iter().all(|&n| n == 3));
    // The first use of each cell keeps a triangle with both its neighbours: it is not
    // on the diagonal.
    for (u, p) in first {
        assert_eq!(wf.mesh.get(u).uv, p);
        assert_eq!(wf.mesh.ring(u).len(), 3);
    }
}

/// The diagonal goes through the corner that is nearly straight, not across it.
#[test]
fn a_quad_is_cut_through_its_flattest_corner() {
    let s = plane();
    // The corner at (2, -0.1) turns by about 6 degrees.
    let mut wf = face(&s, &[(0.0, 0.0), (2.0, -0.1), (4.0, 0.0), (2.0, 2.0)]);
    split_quads(&mut wf.mesh);
    let loops = wf.mesh.loops();
    assert_eq!(loops.len(), 2);
    let mut found = false;
    for l in loops {
        let pts: Vec<_> = wf
            .mesh
            .ring(l)
            .into_iter()
            .map(|u| wf.mesh.get(u).uv)
            .collect();
        assert_eq!(pts.len(), 3);
        found |= pts.contains(&Point2::new(2.0, -0.1)) && pts.contains(&Point2::new(2.0, 2.0));
    }
    assert!(found);
}

fn interior_points(wf: &mut WorkingFace<'_>) -> Vec<(usize, Point2)> {
    (0..wf.mesh.uses.len())
        .filter(|&u| {
            wf.mesh.get(u).flags & cw_brep::facet::mesh::DELETED == 0 && is_interior(&wf.mesh, u)
        })
        .map(|u| (u, wf.mesh.get(u).uv))
        .collect()
}

/// On a uniform triangulated grid every fan is balanced: neither smoothing moves a
/// vertex.
#[test]
fn a_uniform_grid_stays_put() {
    let s = plane();
    let mut wf = gridded(&s);
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    let before = interior_points(&mut wf);
    smooth_near_boundary(&mut wf.mesh, &Flat, 0.01);
    smooth(&mut wf.mesh, false, (1.0, 1.0));
    for (u, p) in before {
        let q = wf.mesh.get(u).uv;
        assert!(
            (q.x - p.x).abs() < 1e-12 && (q.y - p.y).abs() < 1e-12,
            "{p:?} {q:?}"
        );
    }
}

/// A vertex next to the boundary pushed off its place goes back towards the middle of
/// its triangles.
#[test]
fn a_displaced_vertex_next_to_the_boundary_moves_back() {
    let s = plane();
    let mut wf = gridded(&s);
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    let home = Point2::new(4.0 / 15.0, 0.25);
    let ring: Vec<_> = (0..wf.mesh.uses.len())
        .filter(|&u| {
            let p = wf.mesh.get(u).uv;
            wf.mesh.get(u).flags & cw_brep::facet::mesh::DELETED == 0
                && (p.x - home.x).abs() < 1e-12
                && (p.y - home.y).abs() < 1e-12
        })
        .collect();
    assert_eq!(ring.len(), 6);
    let off = Point2::new(home.x + 0.05, home.y + 0.04);
    for &u in &ring {
        wf.mesh.get_mut(u).set_uv(off);
    }
    smooth_near_boundary(&mut wf.mesh, &Flat, 0.01);
    let q = wf.mesh.get(ring[0]).uv;
    let d0 = ((off.x - home.x).powi(2) + (off.y - home.y).powi(2)).sqrt();
    let d1 = ((q.x - home.x).powi(2) + (q.y - home.y).powi(2)).sqrt();
    assert!(d1 < d0 * 0.5, "{q:?}");
    for &u in &ring {
        assert_eq!(wf.mesh.get(u).uv, q);
    }
}
