//! The smooth (limit) geometry of a cage (§4.2 `patches`, §4.3
//! `smoothGeometry`, §4.4 `smoothGeometry`).
//!
//! Everything here is computed from the current cage on every call, so the
//! smooth geometry can never be stale: a vertex or grip move, a crease change or
//! a topology edit is visible the next time it is read (§4.7: the limit surface,
//! `smoothGeometry` and `patches` all update).
//!
//! The evaluation rules are this crate's model of the limit surface: on a
//! regular quad grid they are the cubic B-spline limit; elsewhere they are
//! approximations of the cubic T-spline surface. Edge curves run from the
//! edge's start vertex to its end vertex:
//!
//! * **Vertex.** A smooth vertex of valence *n* lands at
//!   `(n²·v + 4·Σ neighbours + Σ opposite)/(n·(n + 5))`, where the opposite term
//!   of each incident face is the average of its loop vertices that are neither
//!   the vertex nor its two loop neighbours (the face centroid for a triangle);
//!   on a regular quad grid this is the cubic B-spline limit mask. A vertex
//!   with exactly two sharp edges (creased, or on the open boundary) follows
//!   the crease curve `(a + 4·v + b)/6`; a vertex with three or more sharp
//!   edges, or a boundary corner with a single face, stays at its cage
//!   position.
//! * **Edge.** A cubic Bézier curve from the limit point of the start vertex to
//!   that of the end vertex, with inner control points at one and two thirds
//!   of the cage edge. It runs from `startVertex` to `endVertex`.
//! * **Face.** A face with four corners is one bicubic Bézier patch whose
//!   boundary curves are the edge curves of its four sides (taken corner to
//!   corner) and whose interior points are the bicubic B-spline weights of the
//!   four corners. Any other face (a star face) produces one bicubic patch per
//!   corner, from the corner's limit point through the midpoints of its two
//!   sides to the face centre, so star faces produce several patches.

use cw_math::{Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties};

use crate::cage::{Cage, centroid};

/// The clamped cubic Bézier knot vector.
const CUBIC_KNOTS: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
/// Whether an edge is sharp for the limit rules: creased, or on the open
/// boundary (fewer than two faces).
fn is_sharp(cage: &Cage, edge: u32) -> bool {
    let e = cage.raw_edge(edge).expect("live edge");
    e.is_creased() || e.faces().len() < 2
}

/// Where a vertex lands on the limit surface (§4.4 `smoothGeometry`).
#[must_use]
pub(crate) fn limit_point(cage: &Cage, vertex: u32) -> Point3 {
    let v = cage.raw_vertex(vertex).expect("live vertex");
    let p = v.position();
    let faces = cage.raw_vertex_faces(vertex);
    if faces.is_empty() {
        return p;
    }
    let edges: Vec<u32> = v.edges().iter().map(|e| e.index()).collect();
    let sharp: Vec<u32> = edges
        .iter()
        .copied()
        .filter(|&e| is_sharp(cage, e))
        .collect();
    if sharp.len() >= 3 || (sharp.len() == 2 && faces.len() == 1) {
        return p;
    }
    if sharp.len() == 2 {
        let a = cage.position_of(cage.raw_edge(sharp[0]).expect("live").other(vertex));
        let b = cage.position_of(cage.raw_edge(sharp[1]).expect("live").other(vertex));
        return ((a.as_vector() + p.as_vector() * 4.0 + b.as_vector()) / 6.0).as_point();
    }
    let n = edges.len() as f64;
    let mut neighbours = Vector3::ZERO;
    for &e in &edges {
        neighbours += cage
            .position_of(cage.raw_edge(e).expect("live").other(vertex))
            .as_vector();
    }
    let mut opposite = Vector3::ZERO;
    for &face in &faces {
        let f = cage.raw_face(face).expect("live face");
        let loop_vertices = f.raw_vertices();
        let count = loop_vertices.len();
        let at = loop_vertices
            .iter()
            .position(|&x| x == vertex)
            .expect("the vertex is on the face loop");
        let previous = loop_vertices[(at + count - 1) % count];
        let next = loop_vertices[(at + 1) % count];
        let rest: Vec<Point3> = loop_vertices
            .iter()
            .copied()
            .filter(|&x| x != vertex && x != previous && x != next)
            .map(|x| cage.position_of(x))
            .collect();
        opposite += if rest.is_empty() {
            cage.face_centroid(face).as_vector()
        } else {
            centroid(rest.into_iter()).as_vector()
        };
    }
    ((p.as_vector() * (n * n) + neighbours * 4.0 + opposite) / (n * (n + 5.0))).as_point()
}

/// The cubic Bézier control points between two cage vertices: the two limit
/// points at the ends and the cage thirds inside.
fn side_controls(cage: &Cage, a: u32, b: u32) -> [Point3; 4] {
    let pa = cage.position_of(a);
    let pb = cage.position_of(b);
    [
        limit_point(cage, a),
        ((pa.as_vector() * 2.0 + pb.as_vector()) / 3.0).as_point(),
        ((pa.as_vector() + pb.as_vector() * 2.0) / 3.0).as_point(),
        limit_point(cage, b),
    ]
}

/// Left half of a clamped cubic, from the corner to the side midpoint.
fn half_side(cage: &Cage, a: u32, b: u32) -> [Point3; 4] {
    let [p, q, r, s] = side_controls(cage, a, b);
    let mid = |a: Point3, b: Point3| a + (b - a) * 0.5;
    let (ab, bc, cd) = (mid(p, q), mid(q, r), mid(r, s));
    let (left, right) = (mid(ab, bc), mid(bc, cd));
    [p, ab, left, mid(left, right)]
}

/// The edge's image on the limit surface (§4.3 `smoothGeometry`), from
/// `startVertex` to `endVertex`.
#[must_use]
pub(crate) fn edge_curve(cage: &Cage, edge: u32) -> NurbsCurve3 {
    let e = cage.raw_edge(edge).expect("live edge");
    let controls = side_controls(cage, e.start().index(), e.end().index());
    NurbsCurve3::create_non_rational(&controls, 3, &CUBIC_KNOTS, false)
        .expect("a finite cubic Bézier is a valid curve")
}

/// The patches that together equal the face's region of the limit surface
/// (§4.2 `patches`).
#[must_use]
pub(crate) fn face_patches(cage: &Cage, face: u32) -> Vec<NurbsSurface> {
    // Every link at a T-junction must bound its own side curve; otherwise
    // a long patch would span over two different neighbouring trims.
    let corners = cage.raw_face(face).expect("live face").raw_vertices();
    if corners.len() == 4 {
        return vec![quad_patch(cage, corners)];
    }
    let n = corners.len();
    let centre = centroid(corners.iter().map(|&c| limit_point(cage, c)));
    (0..n)
        .map(|k| {
            let corner = corners[k];
            let next = corners[(k + 1) % n];
            let previous = corners[(k + n - 1) % n];
            // u runs from the corner along its outgoing side; v along its
            // incoming side (backwards).
            // A bilinear wedge would replace the two curved sides by chords.
            // Interpolate the inner spokes linearly while preserving both exact
            // cubic boundary halves, including at a mixed quad and star seam.
            let bottom = half_side(cage, corner, next);
            let left = half_side(cage, corner, previous);
            let mut points = Vec::with_capacity(16);
            for (i, x) in bottom.iter().enumerate() {
                for (j, y) in left.iter().enumerate() {
                    let u = i as f64 / 3.;
                    let v = j as f64 / 3.;
                    points.push(
                        (x.as_vector() * (1. - v) + y.as_vector() * (1. - u)
                            - bottom[0].as_vector() * ((1. - u) * (1. - v))
                            + centre.as_vector() * (u * v))
                            .as_point(),
                    );
                }
            }
            NurbsSurface::create(
                3,
                3,
                4,
                4,
                &points,
                &CUBIC_KNOTS,
                &CUBIC_KNOTS,
                &[],
                NurbsSurfaceProperties::NONE,
                NurbsSurfaceProperties::NONE,
            )
            .expect("a finite corner patch is a valid surface")
        })
        .collect()
}

/// The bicubic Bézier patch of a face with four corners `c0..c3` (in loop
/// order): `u` runs from `c0` to `c1`, `v` from `c0` to `c3`.
fn quad_patch(cage: &Cage, corners: &[u32]) -> NurbsSurface {
    let [c0, c1, c2, c3] = [corners[0], corners[1], corners[2], corners[3]];
    let p = |v: u32| cage.position_of(v).as_vector();
    let mut net = [[Point3::ORIGIN; 4]; 4];
    // Boundary rows and columns are the side curves.
    let bottom = side_controls(cage, c0, c1);
    let top = side_controls(cage, c3, c2);
    let left = side_controls(cage, c0, c3);
    let right = side_controls(cage, c1, c2);
    for i in 0..4 {
        net[i][0] = bottom[i];
        net[i][3] = top[i];
        net[0][i] = left[i];
        net[3][i] = right[i];
    }
    let weighted = |own: u32, a: u32, b: u32, far: u32| {
        ((p(own) * 4.0 + p(a) * 2.0 + p(b) * 2.0 + p(far)) / 9.0).as_point()
    };
    net[1][1] = weighted(c0, c1, c3, c2);
    net[2][1] = weighted(c1, c0, c2, c3);
    net[1][2] = weighted(c3, c0, c2, c1);
    net[2][2] = weighted(c2, c1, c3, c0);
    let points: Vec<Point3> = (0..4)
        .flat_map(|i| (0..4).map(move |j| (i, j)))
        .map(|(i, j)| net[i][j])
        .collect();
    NurbsSurface::create(
        3,
        3,
        4,
        4,
        &points,
        &CUBIC_KNOTS,
        &CUBIC_KNOTS,
        &[],
        NurbsSurfaceProperties::NONE,
        NurbsSurfaceProperties::NONE,
    )
    .expect("a finite bicubic patch is a valid surface")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 3×3-face flat grid in the z = 0 plane.
    fn grid() -> (Cage, Vec<Vec<u32>>) {
        let mut cage = Cage::new();
        let ids: Vec<Vec<_>> = (0..4)
            .map(|j| {
                (0..4)
                    .map(|i| {
                        cage.add_vertex(Point3::new(i as f64, j as f64, 0.0))
                            .unwrap()
                    })
                    .collect()
            })
            .collect();
        for j in 0..3 {
            for i in 0..3 {
                cage.add_face(&[ids[j][i], ids[j][i + 1], ids[j + 1][i + 1], ids[j + 1][i]])
                    .unwrap();
            }
        }
        let raw = ids
            .iter()
            .map(|row| row.iter().map(|v| v.index()).collect())
            .collect();
        (cage, raw)
    }

    #[test]
    fn regular_flat_grid_vertices_land_on_themselves() {
        let (cage, ids) = grid();
        // Interior vertices of a uniform flat grid are fixed by the mask.
        for &(i, j) in &[(1usize, 1usize), (2, 1), (1, 2), (2, 2)] {
            let p = limit_point(&cage, ids[j][i]);
            assert!(p.distance_to(Point3::new(i as f64, j as f64, 0.0)) < 1e-12);
        }
        // Boundary corners with a single face stay put.
        assert_eq!(limit_point(&cage, ids[0][0]), Point3::ORIGIN);
    }

    #[test]
    fn moving_a_vertex_moves_its_limit_point_and_the_curves() {
        let (mut cage, ids) = grid();
        let v = ids[1][1];
        let before = limit_point(&cage, v);
        cage.set_vertex_position(v, Point3::new(1.0, 1.0, 3.0));
        let after = limit_point(&cage, v);
        assert!(after.z > 0.0 && after.z < 3.0);
        assert_ne!(before, after);
        // The edge curves and patches touching it follow.
        let edge = cage.find_edge(ids[1][1], ids[1][2]).unwrap();
        let curve = edge_curve(&cage, edge);
        let end = if cage.raw_edge(edge).unwrap().start().index() == v {
            0
        } else {
            3
        };
        assert_eq!(curve.control_points()[end], after);
        let face = cage.raw_vertex_faces(v)[0];
        let patch = &face_patches(&cage, face)[0];
        assert!(patch.control_points().contains(&after));
    }

    #[test]
    fn a_crease_changes_the_limit_point() {
        let (mut cage, ids) = grid();
        let v = ids[1][1];
        cage.set_vertex_position(v, Point3::new(1.0, 1.0, 3.0));
        let smooth = limit_point(&cage, v);
        for (a, b) in [(ids[1][0], ids[1][1]), (ids[1][1], ids[1][2])] {
            let e = cage.find_edge(a, b).unwrap();
            cage.set_edge_creased(e, true);
        }
        let creased = limit_point(&cage, v);
        // Crease rule: (a + 4v + b)/6 along the creased row.
        assert!((creased.z - 2.0).abs() < 1e-12);
        assert_ne!(smooth, creased);
    }

    #[test]
    fn edge_curves_run_from_start_to_end_and_patches_share_them() {
        let (cage, ids) = grid();
        let e = cage.find_edge(ids[1][1], ids[1][2]).unwrap();
        let curve = edge_curve(&cage, e);
        let edge = cage.raw_edge(e).unwrap();
        assert_eq!(
            curve.control_points()[0],
            limit_point(&cage, edge.start().index())
        );
        assert_eq!(
            curve.control_points()[3],
            limit_point(&cage, edge.end().index())
        );
        let face = cage.raw_edge(e).unwrap().faces()[0].index();
        let patches = face_patches(&cage, face);
        assert_eq!(patches.len(), 1);
        assert_eq!(patches[0].degree_u(), 3);
    }

    #[test]
    fn star_faces_produce_one_patch_per_corner() {
        let mut cage = Cage::new();
        let v: Vec<_> = (0..5)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 5.0;
                cage.add_vertex(Point3::new(a.cos(), a.sin(), 0.0)).unwrap()
            })
            .collect();
        let f = cage.add_face(&v).unwrap();
        let patches = face_patches(&cage, f.index());
        assert_eq!(patches.len(), 5);
        // Every star patch starts at its corner's limit point.
        for (patch, corner) in patches.iter().zip(&v) {
            assert_eq!(
                patch.control_points()[0],
                limit_point(&cage, corner.index())
            );
        }
    }
}
