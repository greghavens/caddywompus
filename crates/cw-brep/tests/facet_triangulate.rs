//! Triangulating a face's working mesh: each cell of a laid grid is cut from its lowest
//! corner, so a square cell gets the diagonal from its upper left to its lower right.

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
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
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
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 3);
    let t = triangles(&mut wf);
    assert_eq!(t.len(), 4);
    assert!(t.iter().all(|x| x.len() == 3));
    let loops = wf.mesh.loops();
    assert!((wf.mesh.area(&loops) - 3.0).abs() < 1e-12);
}

/// A loop with a notch in its bottom is not one monotone piece. The half-turned sweep
/// finds the notch's top as a minimum where two pieces meet and joins it to the highest
/// point it sees, (0, 2); the two pieces are then cut into three triangles in all.
#[test]
fn a_notched_loop_is_regularized_into_three_triangles() {
    let s = plane();
    let c = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
    let mut wf = face(&s, &c);
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("regularized");
    let t = triangles(&mut wf);
    let ends = |u| {
        let a = wf.mesh.get(u).uv;
        let b = wf.mesh.get(wf.mesh.get(u).next).uv;
        ((a.x, a.y), (b.x, b.y))
    };
    // The regularization's diagonal is the first edge added after the loop's own.
    assert_eq!(ends(c.len() * 2), ((1.0, 1.0), (0.0, 2.0)));
    // Only the monotone pass's diagonals are returned.
    assert_eq!(made.len(), 1);
    assert_eq!(ends(made[0]), ((1.0, 1.0), (2.0, 2.0)));
    assert_eq!(t.len(), 3);
    assert!(t.iter().all(|x| x.len() == 3));
    let loops = wf.mesh.loops();
    assert!((wf.mesh.area(&loops) - 3.0).abs() < 1e-12);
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
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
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
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    assert_eq!(flip_triangles(&mut wf.mesh, true, (1.0, 1.0), 0.0, None), 0);

    // A quadrilateral cut from its lowest corner's neighbours, (0, 1)–(3, 0).
    let c = [(0.0, 0.0), (3.0, 0.0), (2.0, 1.0), (0.0, 1.0)];
    let mut wf = face(&s, &c);
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 1);
    let (before, after) = aspect_ratios(c[3], c[0], c[1], c[2]);
    let flips = flip_triangles(&mut wf.mesh, false, (1.0, 1.0), 0.0, None);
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

/// The output fans a loop the triangulation left from its first use.
#[test]
fn a_left_loop_is_fanned_from_its_first_use() {
    use cw_brep::facet::triangulate::{SearchOrder, fan_polygons};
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
    fan_polygons(&mut wf.mesh, SearchOrder::Each);
    let t = triangles(&mut wf);
    assert_eq!(t.len(), 4);
    for x in &t {
        assert_eq!(x.len(), 3);
        assert!(x.contains(&(1.0, 0.0)), "{x:?}");
    }
}

/// The per-cell diagonals of a gridded face: '/' from lower left to upper right.
fn diagonals(wf: &mut WorkingFace<'_>, nu: usize, nv: usize, w: f64, h: f64) -> Vec<String> {
    let mut rows = vec![vec!['?'; nu]; nv];
    for t in triangles(wf) {
        for i in 0..3 {
            let (p, q) = (t[i], t[(i + 1) % 3]);
            let (px, py) = (p.0 * nu as f64 / w, p.1 * nv as f64 / h);
            let (qx, qy) = (q.0 * nu as f64 / w, q.1 * nv as f64 / h);
            if (qx - px).abs() > 0.5 && (qy - py).abs() > 0.5 {
                let cx = (px.min(qx) + 0.5) as usize;
                let cy = (py.min(qy) + 0.5) as usize;
                rows[cy][cx] = if (qx - px) * (qy - py) > 0.0 {
                    '/'
                } else {
                    '\\'
                };
            }
        }
    }
    rows.iter().rev().map(|r| r.iter().collect()).collect()
}

/// The top face of a 4 x 3 x 2 box as the render meshes it (triangulation mode 3, two
/// rings from the boundary, then flips with grid edges kept, then the output's fans):
/// the recorded diagonal map of the render's mesh.
#[test]
fn box_top_face_matches_the_recorded_render_diagonals() {
    use cw_brep::facet::flip::flip_triangles;
    use cw_brep::facet::triangulate::{SearchOrder, fan_polygons, fringe};
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let grid = [
        equal(Direction::V, 12, 0.0, 3.0),
        equal(Direction::U, 15, 0.0, 4.0),
    ];
    split_on_grid(&mut wf, &grid, false);
    build_grids(&mut wf, &grid, false, true);
    triangulate(&mut wf.mesh, fringe(3), false, false, &NoTopology).expect("monotone");
    assert_eq!(flip_triangles(&mut wf.mesh, true, (1.0, 1.0), 0.0, None), 0);
    fan_polygons(&mut wf.mesh, SearchOrder::Each);
    let ring = "\\".repeat(15);
    let inner = format!("\\\\{}\\\\", "/".repeat(11));
    let mut want = vec![ring.clone(), ring.clone()];
    want.extend(std::iter::repeat_n(inner, 8));
    want.extend([ring.clone(), ring]);
    assert_eq!(diagonals(&mut wf, 15, 12, 4.0, 3.0), want);
    assert_eq!(triangles(&mut wf).len(), 2 * 15 * 12);
}

/// The triangulation's last step clears the grid-line flag at every inside vertex that
/// only triangles surround, so the flips may turn the grid edges there; a vertex still
/// beside an untriangulated cell keeps it, as does a vertex on the boundary.
#[test]
fn grid_flags_come_off_where_only_triangles_meet() {
    use cw_brep::facet::mesh::{BIT25, DELETED, OUTSIDE};
    let s = plane();
    let (w, h) = (4.0, 3.0);
    let inside = |p: Point2| 0.0 < p.x && p.x < w && 0.0 < p.y && p.y < h;
    for limit in [None, Some(2)] {
        let mut wf = face(&s, &[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]);
        let grid = [
            equal(Direction::U, 15, 0.0, w),
            equal(Direction::V, 12, 0.0, h),
        ];
        split_on_grid(&mut wf, &grid, false);
        build_grids(&mut wf, &grid, false, true);
        triangulate(&mut wf.mesh, limit, false, false, &NoTopology).expect("monotone");
        let m = &wf.mesh;
        let ringed_by_triangles = |u: usize| {
            let mut v = u;
            loop {
                let n = m.get(v).next;
                if m.get(v).flags & OUTSIDE != 0 || m.get(m.get(n).next).next != v {
                    return false;
                }
                v = m.get(v).mate;
                if v == u {
                    return true;
                }
            }
        };
        let (mut cleared, mut kept_inside, mut kept_boundary) = (0, 0, 0);
        for u in 0..m.uses.len() {
            let f = m.get(u).flags;
            if f & DELETED != 0 || f & OUTSIDE != 0 {
                continue;
            }
            let at = m.get(u).uv;
            if ringed_by_triangles(u) {
                assert_eq!(f & BIT25, 0, "{limit:?} {at:?}");
                cleared += 1;
            } else if f & BIT25 != 0 {
                if inside(at) {
                    kept_inside += 1;
                } else {
                    kept_boundary += 1;
                }
            }
        }
        assert!(cleared > 0 && kept_boundary > 0, "{limit:?}");
        assert_eq!(kept_inside > 0, limit.is_some(), "{limit:?}");
    }
}

/// An edge with no model-space length (here the top side of a square that the surface
/// pinches to one point) is flagged on both its sides; the other edges are not, and
/// every position is left current. The triangles along it are flagged at it too.
#[test]
fn edges_with_no_model_length_are_flagged() {
    use cw_brep::facet::degenerate::{mark_degenerate_loops, mark_short_edges};
    use cw_brep::facet::mesh::{DELETED, ON_BOX};
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
    let pinch = |p: Point2| Point3::new((1.0 - p.y) * p.x, p.y, 0.0);
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    mark_short_edges(&mut wf.mesh, &pinch);
    mark_degenerate_loops(&mut wf.mesh);
    let m = &wf.mesh;
    let mut short = 0;
    for u in 0..m.uses.len() {
        let x = m.get(u);
        if x.flags & DELETED != 0 {
            continue;
        }
        assert!(!x.position_stale, "{u}");
        let n = m.get(x.next);
        let collapsed = x.position.distance_to(n.position) == 0.0;
        if collapsed {
            short += 1;
            assert_ne!(x.flags & ON_BOX, 0, "{u}");
        } else {
            assert_eq!(x.flags & ON_BOX, 0, "{u}");
        }
    }
    assert!(short > 0);
}

/// A working face's flips: a lone quadrilateral P (1, 0.5 − `dip`), B (2, 0), C (2, 1),
/// D (0, 1), which the triangulation cuts along B–D with P just below that diagonal, so
/// its two triangles each have two sides on the boundary. `lift` raises the surface
/// (z = lift·(u + 2v − 2)², zero along B–D), which takes the other diagonal's end C off
/// the tangent planes; `collapse` maps the side B–C to one model point. Returns whether
/// it flipped.
fn face_flip(dip: f64, lift: f64, collapse: bool, planar: bool) -> bool {
    use cw_brep::facet::flip::{FaceFlip, flip_face_triangles};
    let s = plane();
    let mut wf = face(&s, &[(1.0, 0.5 - dip), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0)]);
    let made = triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    assert_eq!(made.len(), 1);
    let ends = [
        wf.mesh.get(made[0]).uv,
        wf.mesh.get(wf.mesh.get(made[0]).next).uv,
    ];
    assert!(ends.contains(&Point2::new(2.0, 0.0)) && ends.contains(&Point2::new(0.0, 1.0)));
    let position = |uv: Point2| {
        let y = if collapse { uv.y * (2.0 - uv.x) } else { uv.y };
        Point3::new(uv.x, y, lift * (uv.x + 2.0 * uv.y - 2.0).powi(2))
    };
    let normal = |_: Point2| Vector3::Z;
    let f = FaceFlip {
        position: &position,
        normal: &normal,
        planar,
    };
    flip_face_triangles(&mut wf.mesh, false, (1.0, 1.0), 0.0, &f) == 1
}

/// The working-face rule: the other diagonal must be better and lie off the tangent
/// planes no more, unless a triangle with two boundary sides gains more than 128 times; no
/// side of either triangle may have no model length; a planar face's normals never decide.
#[test]
fn a_working_face_flips_by_the_face_rule() {
    use cw_brep::facet::flip::aspect_ratios;
    let (b, c, d) = ((2.0, 0.0), (2.0, 1.0), (0.0, 1.0));
    // A thin sliver: the other diagonal is more than 128 times better.
    let (before, after) = aspect_ratios(b, c, d, (1.0, 0.4995));
    assert!(before * 128.0 < after, "{before} {after}");
    assert!(face_flip(0.0005, 0.01, false, false));
    // A wider sliver: better, but not 128 times.
    let (before, after) = aspect_ratios(b, c, d, (1.0, 0.45));
    assert!(
        1e-10 + before < after && after <= before * 128.0,
        "{before} {after}"
    );
    assert!(!face_flip(0.05, 0.01, false, false));
    assert!(face_flip(0.05, 0.0, false, false));
    assert!(!face_flip(0.05, 0.0, true, false));
    assert!(face_flip(0.05, 0.01, false, true));
}

/// Once the edges with no model length have been flagged, a stale inside use takes the
/// position (and singular flag) of a use of its vertex at the same parameters whose
/// position is current; an outside use, or one whose vertex has no such use, stays stale.
#[test]
fn a_stale_use_takes_its_vertex_position() {
    use cw_brep::facet::degenerate::{mark_short_edges, refresh_from_vertex};
    use cw_brep::facet::mesh::{DELETED, OUTSIDE, SINGULAR};
    let s = plane();
    let mut wf = face(&s, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    let lift = |p: Point2| Point3::new(p.x, p.y, p.x + 2.0 * p.y);
    assert!(!wf.mesh.positions_kept);
    mark_short_edges(&mut wf.mesh, &lift);
    assert!(wf.mesh.positions_kept);
    let m = &mut wf.mesh;
    let live = |m: &cw_brep::facet::mesh::UseSet, f: u32| {
        (0..m.uses.len())
            .filter(|&u| m.get(u).flags & DELETED == 0 && m.get(u).flags & OUTSIDE == f)
            .collect::<Vec<_>>()
    };
    // An inside use at a vertex with another inside use.
    let u = live(m, 0)
        .into_iter()
        .find(|&u| {
            let mut v = m.get(u).mate;
            while v != u {
                if m.get(v).flags & OUTSIDE == 0 {
                    return true;
                }
                v = m.get(v).mate;
            }
            false
        })
        .expect("a shared vertex");
    let mut v = m.get(u).mate;
    while m.get(v).flags & OUTSIDE != 0 {
        v = m.get(v).mate;
    }
    m.set_flag(v, SINGULAR, true);
    m.get_mut(u).position = Point3::new(9.0, 9.0, 9.0);
    m.get_mut(u).position_stale = true;
    assert!(refresh_from_vertex(m, u));
    let w = m.get(u);
    assert!(!w.position_stale);
    assert_eq!(w.position, lift(w.uv));
    assert_ne!(w.flags & SINGULAR, 0);
    // An outside use is not refreshed.
    let o = live(m, OUTSIDE)[0];
    m.get_mut(o).position_stale = true;
    assert!(!refresh_from_vertex(m, o));
    assert!(m.get(o).position_stale);
    // Nor is a use whose vertex has no current use at its parameters.
    let mut x = u;
    loop {
        m.get_mut(x).position_stale = true;
        x = m.get(x).mate;
        if x == u {
            break;
        }
    }
    assert!(!refresh_from_vertex(m, u));
}

/// A working face's flip moves two uses onto the new diagonal's ends; each takes the
/// position the uses of its new vertex already have, so every inside use's position
/// stays current and its own vertex's.
#[test]
fn a_flip_keeps_inside_positions_current() {
    use cw_brep::facet::flip::{FaceFlip, flip_face_triangles};
    use cw_brep::facet::mesh::{DELETED, OUTSIDE};
    let s = plane();
    let mut wf = face(&s, &[(1.0, 0.4995), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0)]);
    triangulate(&mut wf.mesh, None, false, false, &NoTopology).expect("monotone");
    let position = |uv: Point2| Point3::new(uv.x, uv.y, 0.01 * (uv.x + 2.0 * uv.y - 2.0).powi(2));
    let normal = |_: Point2| Vector3::Z;
    let f = FaceFlip {
        position: &position,
        normal: &normal,
        planar: false,
    };
    assert_eq!(
        flip_face_triangles(&mut wf.mesh, false, (1.0, 1.0), 0.0, &f),
        1
    );
    let m = &wf.mesh;
    for u in 0..m.uses.len() {
        let x = m.get(u);
        if x.flags & (DELETED | OUTSIDE) != 0 {
            continue;
        }
        assert!(!x.position_stale, "use {u} stale");
        assert_eq!(x.position, position(x.uv), "use {u}");
    }
}

/// A face with one outer loop and holes and no stored order is walked holes first and
/// outer loop last, as stored bodies list such faces; a stored order is walked as
/// stored, and a face with only an outer loop as it stands.
#[test]
fn holes_are_walked_before_the_outer_loop() {
    use cw_brep::facet::face::facet_loop_order;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_topology::loops::{LoopType, loop_type};
    let manager = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0)
        .expect("box");
    let mut body = manager.create_box(&obb).expect("box body");
    let tool = manager
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, -3.0),
            0.5,
            Point3::new(0.0, 0.0, 3.0),
            0.5,
        )
        .expect("cylinder");
    assert!(
        manager
            .boolean_operation(Some(&mut body), Some(&tool), 0)
            .expect("cut")
    );
    let mut holed = 0;
    for f in body.faces() {
        let topo = body.topology();
        let face = topo.face(f).expect("face");
        let order = facet_loop_order(topo, f);
        let kinds: Vec<LoopType> = face.loops.iter().map(|&l| loop_type(topo, l)).collect();
        if kinds.contains(&LoopType::Hole) {
            holed += 1;
            assert_eq!(loop_type(topo, order[0]), LoopType::Hole);
            assert_eq!(loop_type(topo, *order.last().unwrap()), LoopType::Outer);
            let mut sorted = order.clone();
            sorted.sort();
            let mut all = face.loops.clone();
            all.sort();
            assert_eq!(sorted, all);
        } else {
            assert_eq!(order, face.loops);
        }
    }
    assert_eq!(holed, 2);
    // A stored order wins.
    let f = body
        .faces()
        .into_iter()
        .find(|&f| {
            body.topology().face(f).unwrap().loops.len() == 2 && {
                let t = body.topology();
                t.face(f)
                    .unwrap()
                    .loops
                    .iter()
                    .any(|&l| loop_type(t, l) == LoopType::Hole)
            }
        })
        .unwrap();
    let outer_first: Vec<u32> = {
        let t = body.topology();
        let face = t.face(f).unwrap();
        let k = face
            .loops
            .iter()
            .position(|&l| loop_type(t, l) == LoopType::Outer)
            .unwrap();
        vec![u32::try_from(k).unwrap(), u32::try_from(1 - k).unwrap()]
    };
    body.topology_mut().parts_mut().faces[f.index() as usize].stored_loop_order = outer_first;
    let t = body.topology();
    assert_eq!(loop_type(t, facet_loop_order(t, f)[0]), LoopType::Outer);
}
