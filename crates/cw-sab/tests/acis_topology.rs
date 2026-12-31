//! Stored bodies the kernel's topology rules would refuse as they stand, and the forms
//! the entity layer builds them in: slits taken out of loops, the outer loop put first,
//! loops pinched at a vertex, faces meeting only at a vertex or along an edge more than
//! two faces use, and curves fitted to vertices that sit off them by the file's
//! tolerance.

use cw_geom::{Arc3D, Circle3D, Curve3D, Line3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_sab::acis::entities::form::{XBody, XCoedge, XEdge, XFace, XShell};
use cw_sab::acis::entities::topology::to_topology;

fn p(x: f64, y: f64) -> Point3 {
    Point3::new(x, y, 0.0)
}

fn plane() -> Surface {
    Surface::Plane(Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0)).unwrap())
}

/// A body of straight edges from vertex index pairs.
fn lines(vertices: Vec<Point3>, edges: &[(usize, usize)]) -> XBody {
    let edges = edges
        .iter()
        .map(|&(a, b)| XEdge {
            curve: Curve3D::Line(Line3D::create(vertices[a], vertices[b]).unwrap()),
            start: a,
            end: b,
            degenerate: false,
            params: None,
            discontinuities: None,
        })
        .collect();
    XBody {
        wires: Vec::new(),
        vertices,
        edges,
        lumps: Vec::new(),
    }
}

fn run(spec: &[(usize, bool)]) -> Vec<XCoedge> {
    spec.iter()
        .map(|&(edge, forward)| XCoedge { edge, forward })
        .collect()
}

fn sheet(x: &mut XBody, faces: Vec<Vec<Vec<XCoedge>>>) {
    x.lumps = vec![vec![XShell {
        faces: faces
            .into_iter()
            .map(|loops| XFace {
                surface: plane(),
                same_sense: true,
                loops,
                blend: None,
            })
            .collect(),
        closed: false,
    }]];
}

fn square() -> Vec<Point3> {
    vec![p(0.0, 0.0), p(4.0, 0.0), p(4.0, 4.0), p(0.0, 4.0)]
}

#[test]
fn a_dangling_slit_is_taken_out_of_its_loop() {
    let mut v = square();
    v.push(p(2.0, 2.0));
    let mut x = lines(v, &[(0, 1), (1, 2), (2, 3), (3, 0), (0, 4)]);
    sheet(
        &mut x,
        vec![vec![run(&[
            (4, true),
            (4, false),
            (0, true),
            (1, true),
            (2, true),
            (3, true),
        ])]],
    );
    let b = to_topology(&x).expect("builds");
    let face = b.topology.parts().faces.len();
    assert_eq!(face, 1);
    let loops = b.topology.face_loops(cw_topology::FaceId::new(0));
    assert_eq!(loops.len(), 1);
    assert_eq!(b.topology.loop_coedges(loops[0]).len(), 4);
}

#[test]
fn a_slit_joining_a_hole_leaves_two_loops_outer_first() {
    let mut v = square();
    v.extend([p(1.0, 1.0), p(1.0, 3.0), p(3.0, 3.0), p(3.0, 1.0)]);
    let mut x = lines(
        v,
        &[
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
        ],
    );
    // Outer boundary, across the slit, round the hole clockwise, back across.
    sheet(
        &mut x,
        vec![vec![run(&[
            (0, true),
            (1, true),
            (2, true),
            (3, true),
            (8, true),
            (4, true),
            (5, true),
            (6, true),
            (7, true),
            (8, false),
        ])]],
    );
    let b = to_topology(&x).expect("builds");
    let loops = b.topology.face_loops(cw_topology::FaceId::new(0));
    assert_eq!(loops.len(), 2);
    let first = b.topology.loop_coedges(loops[0]);
    let outer_edges: Vec<u32> = first
        .iter()
        .map(|c| b.topology.coedge(*c).unwrap().edge.index())
        .collect();
    let mut sorted = outer_edges.clone();
    sorted.sort_unstable();
    assert_eq!(sorted, vec![0, 1, 2, 3]);
}

#[test]
fn a_hole_listed_first_is_put_after_the_outer_loop() {
    let mut v = square();
    v.extend([p(1.0, 1.0), p(1.0, 3.0), p(3.0, 3.0), p(3.0, 1.0)]);
    let mut x = lines(
        v,
        &[
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
        ],
    );
    sheet(
        &mut x,
        vec![vec![
            run(&[(4, true), (5, true), (6, true), (7, true)]),
            run(&[(0, true), (1, true), (2, true), (3, true)]),
        ]],
    );
    let b = to_topology(&x).expect("builds");
    let loops = b.topology.face_loops(cw_topology::FaceId::new(0));
    let c = b.topology.loop_coedges(loops[0])[0];
    assert_eq!(b.topology.coedge(c).unwrap().edge.index(), 0);
    // The faceter still walks them hole first, as the file lists them.
    let f = b.topology.face(cw_topology::FaceId::new(0)).unwrap();
    assert_eq!(f.facet_loops(), vec![loops[1], loops[0]]);
}

/// Loops the file already lists outer first record no separate order.
#[test]
fn an_outer_loop_listed_first_records_no_order() {
    let mut v = square();
    v.extend([p(1.0, 1.0), p(1.0, 3.0), p(3.0, 3.0), p(3.0, 1.0)]);
    let mut x = lines(
        v,
        &[
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
        ],
    );
    sheet(
        &mut x,
        vec![vec![
            run(&[(0, true), (1, true), (2, true), (3, true)]),
            run(&[(4, true), (5, true), (6, true), (7, true)]),
        ]],
    );
    let b = to_topology(&x).expect("builds");
    let f = b.topology.face(cw_topology::FaceId::new(0)).unwrap();
    assert!(f.stored_loop_order.is_empty());
    assert_eq!(f.facet_loops(), f.loops);
}

#[test]
fn a_loop_pinched_at_a_vertex_builds() {
    // A square with a triangular hole whose corner touches the square's corner 0,
    // written as one loop through vertex 0 twice.
    let mut v = square();
    v.extend([p(1.0, 2.0), p(2.0, 1.0)]);
    let mut x = lines(v, &[(0, 1), (1, 2), (2, 3), (3, 0), (0, 4), (4, 5), (5, 0)]);
    sheet(
        &mut x,
        vec![vec![run(&[
            (0, true),
            (1, true),
            (2, true),
            (3, true),
            (4, true),
            (5, true),
            (6, true),
        ])]],
    );
    to_topology(&x).expect("builds");
}

#[test]
fn faces_meeting_only_at_a_vertex_share_it() {
    let v = vec![
        p(0.0, 0.0),
        p(1.0, 0.0),
        p(0.0, 1.0),
        p(-1.0, 0.0),
        p(0.0, -1.0),
    ];
    let mut x = lines(v, &[(0, 1), (1, 2), (2, 0), (0, 3), (3, 4), (4, 0)]);
    sheet(
        &mut x,
        vec![
            vec![run(&[(0, true), (1, true), (2, true)])],
            vec![run(&[(3, true), (4, true), (5, true)])],
        ],
    );
    let b = to_topology(&x).expect("builds");
    assert_eq!(b.topology.parts().vertices.len(), 5);
}

#[test]
fn an_edge_three_faces_use_stays_one_edge() {
    let v = vec![
        p(0.0, 0.0),
        p(1.0, 0.0),
        p(0.5, 1.0),
        p(0.5, -1.0),
        Point3::new(0.5, 0.0, 1.0),
    ];
    let mut x = lines(v, &[(0, 1), (1, 2), (2, 0), (1, 3), (3, 0), (1, 4), (4, 0)]);
    sheet(
        &mut x,
        vec![
            vec![run(&[(0, true), (1, true), (2, true)])],
            vec![run(&[(0, false), (4, false), (3, false)])],
            vec![run(&[(0, true), (5, true), (6, true)])],
        ],
    );
    // The third face is not planar with the others: give it its own plane.
    x.lumps[0][0].faces[2].surface = Surface::Plane(
        Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, -1.0, 0.0)).unwrap(),
    );
    let b = to_topology(&x).expect("builds");
    assert_eq!(b.topology.parts().edges.len(), 7);
}

#[test]
fn a_circle_is_fitted_to_a_vertex_above_its_plane() {
    let v = [Point3::new(2.0, 0.0, 1e-7)];
    let circle =
        Circle3D::create_by_center(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 2.0)
            .unwrap();
    let curve =
        cw_sab::acis::entities::geometry::trim_curve(&Curve3D::Circle(circle), v[0], v[0], true)
            .unwrap();
    let r = curve.parameter_range();
    let start = curve.evaluate(r.start, 0).unwrap().point;
    assert!(start.distance_to(v[0]) <= 1e-12);
}

#[test]
fn an_arc_is_fitted_to_vertices_off_its_circle() {
    let center = Point3::new(0.0, 0.0, 0.0);
    let arc = Arc3D::create_by_center(
        center,
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
        1.3,
        0.0,
        0.11,
    )
    .unwrap();
    let p0 = Point3::new(1.3, 0.0, 0.0);
    let p1 = Point3::new(
        (1.3 - 1e-7) * 0.11f64.cos(),
        (1.3 - 1e-7) * 0.11f64.sin(),
        0.0,
    );
    let curve =
        cw_sab::acis::entities::geometry::trim_curve(&Curve3D::Arc(arc), p0, p1, false).unwrap();
    let r = curve.parameter_range();
    assert!(curve.evaluate(r.start, 0).unwrap().point.distance_to(p0) <= 1e-12);
    assert!(curve.evaluate(r.end, 0).unwrap().point.distance_to(p1) <= 1e-12);
}

#[test]
fn an_ellipse_is_fitted_to_vertices_off_it() {
    let e = cw_geom::Ellipse3D::create(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
        2.0,
        1.0,
    )
    .unwrap();
    let p0 = Point3::new(2.0, 0.0, 0.0);
    let t: f64 = 1.0;
    let p1 = Point3::new(2.0 * t.cos() + 3e-10, t.sin(), 0.0);
    let curve =
        cw_sab::acis::entities::geometry::trim_curve(&Curve3D::Ellipse(e), p0, p1, false).unwrap();
    let r = curve.parameter_range();
    assert!(curve.evaluate(r.start, 0).unwrap().point.distance_to(p0) <= 1e-12);
    assert!(curve.evaluate(r.end, 0).unwrap().point.distance_to(p1) <= 1e-12);
}

/// A cone whose material is inside it (a drill point) stays a cone, its face marked
/// reversed, and keeps the tip's pole loop as a forward cone does; the tip vertex, a
/// little off the apex in the file, is moved onto it.
#[test]
fn a_reversed_cone_with_its_tip_builds() {
    let cone = cw_geom::Cone::create(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        1.0,
        -std::f64::consts::FRAC_PI_4,
    )
    .unwrap();
    let apex = cone.apex();
    let tip = apex + Vector3::new(1e-8, 0.0, 0.0);
    let rim = Point3::new(1.0, 0.0, 0.0);
    let circle =
        Circle3D::create_by_center(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 1.0)
            .unwrap();
    let rim_curve =
        cw_sab::acis::entities::geometry::trim_curve(&Curve3D::Circle(circle), rim, rim, true)
            .unwrap();
    let x = XBody {
        wires: Vec::new(),
        vertices: vec![tip, rim],
        edges: vec![
            XEdge {
                curve: Curve3D::Line(
                    Line3D::create(tip, tip + Vector3::new(1.0, 0.0, 0.0)).unwrap(),
                ),
                start: 0,
                end: 0,
                degenerate: true,
                params: None,
                discontinuities: None,
            },
            XEdge {
                curve: rim_curve,
                start: 1,
                end: 1,
                degenerate: false,
                params: None,
                discontinuities: None,
            },
        ],
        lumps: vec![vec![XShell {
            faces: vec![
                XFace {
                    surface: Surface::Cone(cone),
                    same_sense: false,
                    loops: vec![run(&[(0, true)]), run(&[(1, true)])],
                    blend: None,
                },
                XFace {
                    surface: Surface::Plane(
                        Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                            .unwrap(),
                    ),
                    // The material lies above the cap: the face runs against the plane's
                    // +z normal.
                    same_sense: false,
                    loops: vec![run(&[(1, false)])],
                    blend: None,
                },
            ],
            closed: false,
        }]],
    };
    let b = to_topology(&x).expect("builds");
    assert_eq!(b.topology.parts().vertices[0].point, apex);
    let f = b.topology.face(cw_topology::FaceId::new(0)).expect("face");
    assert!(matches!(f.surface, Surface::Cone(_)));
    assert!(f.reversed);
    assert_eq!(b.topology.face_loops(cw_topology::FaceId::new(0)).len(), 2);
}

/// A cone record with a negative cosine narrows along its axis: the slope is
/// `sine / cosine`, so sine 0.5 with cosine -0.866 is a half angle of -30 degrees.
#[test]
fn a_negative_cosine_cone_narrows_along_its_axis() {
    use cw_sab::acis::entities::geometry::ConeSense;
    let axis = Vector3::new(0.0, 0.0, 1.0);
    let c = 3f64.sqrt() / 2.0;
    let (_, half) = ConeSense::new(0.5, -c).kernel_axis_and_half_angle(axis);
    assert!((half + std::f64::consts::FRAC_PI_6).abs() < 1e-12, "{half}");
    let (_, half) = ConeSense::new(0.5, c).kernel_axis_and_half_angle(axis);
    assert!((half - std::f64::consts::FRAC_PI_6).abs() < 1e-12, "{half}");
    let (_, half) = ConeSense::new(-0.5, c).kernel_axis_and_half_angle(axis);
    assert!((half + std::f64::consts::FRAC_PI_6).abs() < 1e-12, "{half}");
}

/// The parameters a stored edge gives its vertices are kept on the built edge (the faceter
/// numbers a straight edge's points by them) and written back out with it.
#[test]
fn stored_edge_parameters_are_kept() {
    let mut x = lines(square(), &[(0, 1), (1, 2), (2, 3), (3, 0)]);
    x.edges[0].params = Some((0.0, 1.0));
    x.edges[1].params = Some((4.0, 0.0));
    sheet(
        &mut x,
        vec![vec![run(&[(0, true), (1, true), (2, true), (3, true)])]],
    );
    let b = to_topology(&x).expect("builds");
    let stored: Vec<Option<(f64, f64)>> = b
        .topology
        .parts()
        .edges
        .iter()
        .map(|e| e.stored_parameters)
        .collect();
    assert_eq!(stored, vec![Some((0.0, 1.0)), Some((4.0, 0.0)), None, None]);
    let back =
        cw_sab::acis::entities::topology::from_topology(&b.topology, b.body).expect("writes");
    let mut params: Vec<Option<(f64, f64)>> = back.edges.iter().map(|e| e.params).collect();
    params.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(params, vec![None, None, Some((0.0, 1.0)), Some((4.0, 0.0))]);
}
