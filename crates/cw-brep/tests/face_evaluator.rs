//! The face evaluator (§5.8 `BRepFace.evaluator`): the trimmed area, trimmed-face
//! membership, the face's parameter box, trimmed iso curves, and the untrimmed point,
//! normal, curvature and parameter calls.

use std::f64::consts::PI;

use cw_brep::{BRepBody, BRepBodyDefinition, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_geom::{Circle3D, Curve3D, Line3D, Plane, Sphere, Surface};
use cw_math::eval::{EvalError, IsoDirection, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_topology::FaceId;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * b.abs().max(1.0)
}

fn xy_plane() -> Surface {
    Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::Z).expect("valid plane"))
}

/// The 10×10 plate on the XY plane with a radius-2 hole centred at (5, 5).
fn holed_plate(reversed: bool) -> BRepBody {
    let def = BRepBodyDefinition::create();
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
    let verts: Vec<_> = corners
        .iter()
        .map(|&(x, y)| def.create_vertex_definition(Point3::new(x, y, 0.0)))
        .collect();
    let face = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(xy_plane(), reversed);
    let outer = face.loop_definitions().add();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        let curve = Curve3D::Line(
            Line3D::create(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0))
                .expect("valid segment"),
        );
        let edge = def.create_edge_definition_by_curve(
            verts[k].clone(),
            verts[(k + 1) % 4].clone(),
            curve,
        );
        outer.b_rep_co_edge_definitions().add(edge, false);
    }
    let circle =
        Circle3D::create_by_center(Point3::new(5.0, 5.0, 0.0), Vector3::Z, 2.0).expect("circle");
    let seam = def.create_vertex_definition(
        Point3::new(5.0, 5.0, 0.0) + circle.reference_vector().normalized() * 2.0,
    );
    let hole_edge =
        def.create_edge_definition_by_curve(seam.clone(), seam, Curve3D::Circle(circle));
    face.loop_definitions()
        .add()
        .b_rep_co_edge_definitions()
        .add(hole_edge, true);
    def.create_body().expect("the plate builds")
}

fn first_face(body: &BRepBody) -> FaceId {
    body.faces()[0]
}

/// The face of `body` on a surface of the kind `pick` accepts.
fn face_where(body: &BRepBody, pick: impl Fn(&Surface) -> bool) -> FaceId {
    body.faces()
        .into_iter()
        .find(|&f| pick(&body.face(f).expect("the face resolves").surface))
        .expect("the face exists")
}

#[test]
fn holed_plate_area_subtracts_the_hole() {
    let body = holed_plate(false);
    let eval = body
        .face_evaluator(first_face(&body))
        .expect("the evaluator");
    let area = eval.area().expect("the area");
    assert!(close(area, 100.0 - 4.0 * PI), "area {area}");
}

#[test]
fn reversed_face_area_is_positive_and_normal_flips() {
    let body = holed_plate(true);
    let face = first_face(&body);
    assert!(body.is_param_reversed(face));
    let eval = body.face_evaluator(face).expect("the evaluator");
    let area = eval.area().expect("the area");
    assert!(close(area, 100.0 - 4.0 * PI), "area {area}");
    let uv = eval
        .parameter_at_point(Point3::new(20.0, 20.0, 0.0))
        .expect("the parameter");
    let n = eval.normal_at_parameter(uv).expect("the normal");
    assert!((n - Vector3::new(0.0, 0.0, -1.0)).length() < 1e-12);

    let plain = holed_plate(false);
    let eval = plain
        .face_evaluator(first_face(&plain))
        .expect("the evaluator");
    let n = eval.normal_at_parameter(uv).expect("the normal");
    assert!((n - Vector3::Z).length() < 1e-12);
}

#[test]
fn holed_plate_membership() {
    let body = holed_plate(false);
    let eval = body
        .face_evaluator(first_face(&body))
        .expect("the evaluator");
    let uv = |x: f64, y: f64| {
        eval.parameter_at_point(Point3::new(x, y, 0.0))
            .expect("the parameter")
    };
    for (x, y, expected) in [
        (1.0, 1.0, true),
        (5.0, 5.0, false),
        (0.0, 5.0, true),
        (7.0, 5.0, true),
        (0.0, 0.0, true),
        (-5e-7, 5.0, true),
        (-2e-6, 5.0, false),
        (11.0, 5.0, false),
        (7.0 + 5e-7, 5.0, true),
        (6.0, 5.0, false),
    ] {
        assert_eq!(
            eval.is_parameter_on_face(uv(x, y)),
            expected,
            "({x}, {y}) should be {expected}"
        );
    }
    assert!(!eval.is_parameter_on_face(Point2::new(f64::NAN, 0.0)));
    assert!(!eval.is_parameter_on_face(Point2::new(f64::INFINITY, 0.0)));
}

#[test]
fn point_calls_ignore_the_trim() {
    let body = holed_plate(false);
    let eval = body
        .face_evaluator(first_face(&body))
        .expect("the evaluator");
    for p in [Point3::new(20.0, 20.0, 0.0), Point3::new(5.0, 5.0, 0.0)] {
        let uv = eval.parameter_at_point(p).expect("the parameter");
        assert!(eval.point_at(uv).expect("the point").distance_to(p) < 1e-12);
    }
    // A point off the surface still gets the parameters of its projection.
    let off = eval
        .parameter_at_point(Point3::new(3.0, 4.0, 7.0))
        .expect("the parameter");
    let on = eval
        .parameter_at_point(Point3::new(3.0, 4.0, 0.0))
        .expect("the parameter");
    assert!(off.distance_to(on) < 1e-12);
    // Batches: an empty batch succeeds.
    let mut out: [Point3; 0] = [];
    eval.points_at(&[], &mut out).expect("the empty batch");
    // A failing element fails the whole batch and writes nothing.
    let sentinel = Point3::new(-7.0, -7.0, -7.0);
    let mut out = [sentinel; 2];
    assert!(
        eval.points_at(
            &[Point2::new(1.0, 1.0), Point2::new(f64::NAN, 0.0)],
            &mut out
        )
        .is_err()
    );
    assert_eq!(out, [sentinel; 2]);
}

#[test]
fn parametric_range_is_the_face_box() {
    let body = holed_plate(false);
    let eval = body
        .face_evaluator(first_face(&body))
        .expect("the evaluator");
    let a = eval.parameter_at_point(Point3::ORIGIN).expect("corner");
    let b = eval
        .parameter_at_point(Point3::new(10.0, 10.0, 0.0))
        .expect("corner");
    let r = eval.parametric_range();
    assert!(close(r.min.x, a.x.min(b.x)) && close(r.max.x, a.x.max(b.x)));
    assert!(close(r.min.y, a.y.min(b.y)) && close(r.max.y, a.y.max(b.y)));
}

#[test]
fn iso_curve_is_trimmed_by_the_hole() {
    let body = holed_plate(false);
    let eval = body
        .face_evaluator(first_face(&body))
        .expect("the evaluator");
    let mid = eval
        .parameter_at_point(Point3::new(5.0, 5.0, 0.0))
        .expect("the parameter");
    let mut spans = Vec::new();
    eval.iso_curve_spans(mid.y, IsoDirection::U, &mut spans)
        .expect("the spans");
    assert_eq!(spans.len(), 2, "{spans:?}");
    let ends: Vec<f64> = spans
        .iter()
        .flat_map(|s| [s.start, s.end])
        .map(|u| eval.point_at(Point2::new(u, mid.y)).expect("the point").x)
        .collect();
    let mut xs = ends.clone();
    xs.sort_by(f64::total_cmp);
    for (x, want) in xs.iter().zip([0.0, 3.0, 7.0, 10.0]) {
        assert!((x - want).abs() < 1e-9, "{ends:?}");
    }
}

#[test]
fn double_sided_sheet_counts_once() {
    let mgr = TemporaryBRepManager::get();
    let seg = |a: Point3, b: Point3| Curve3D::Line(Line3D::create(a, b).expect("segment"));
    let p = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(4.0, 0.0, 0.0),
        Point3::new(4.0, 3.0, 0.0),
        Point3::new(0.0, 3.0, 0.0),
    ];
    let curves: Vec<Curve3D> = (0..4).map(|k| seg(p[k], p[(k + 1) % 4])).collect();
    let (wire, _) = mgr
        .create_wire_from_curves(&curves, false)
        .expect("the wire");
    let sheet = mgr
        .create_face_from_planar_wires(&[wire])
        .expect("the sheet");
    let face = first_face(&sheet);
    assert!(sheet.is_double_sided(face));
    let area = sheet
        .face_evaluator(face)
        .expect("evaluator")
        .area()
        .expect("area");
    assert!(close(area, 12.0), "area {area}");
}

#[test]
fn zero_height_box_sheet_area() {
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 4.0, 0.0)
        .expect("valid box");
    let body = TemporaryBRepManager::get().create_box(&obb).expect("sheet");
    let area = body
        .face_evaluator(first_face(&body))
        .expect("evaluator")
        .area()
        .expect("area");
    assert!(close(area, 8.0), "area {area}");
}

#[test]
fn full_sphere_area_membership_and_range() {
    let body = TemporaryBRepManager::get()
        .create_sphere(Point3::ORIGIN, 3.0)
        .expect("sphere");
    let eval = body.face_evaluator(first_face(&body)).expect("evaluator");
    let area = eval.area().expect("area");
    assert!(close(area, 36.0 * PI), "area {area}");
    for uv in [
        Point2::new(0.3, 0.2),
        Point2::new(1.0, PI / 2.0),
        Point2::new(-2.0, -PI / 2.0),
        Point2::new(0.5, 2.0),
    ] {
        assert!(eval.is_parameter_on_face(uv), "{uv:?}");
    }
    // Latitude (u) spans the poles, longitude (v) a whole turn.
    let r = eval.parametric_range();
    let v = eval.v_range();
    assert!(close(v.end - v.start, 2.0 * PI));
    assert!(close(r.min.y, v.start) && close(r.max.y, v.end), "{r:?}");
    assert!(
        close(r.min.x, -PI / 2.0) && close(r.max.x, PI / 2.0),
        "{r:?}"
    );
}

#[test]
fn full_torus_area() {
    let body = TemporaryBRepManager::get()
        .create_torus(Point3::ORIGIN, Vector3::Z, 5.0, 1.0)
        .expect("torus");
    let area = body
        .face_evaluator(first_face(&body))
        .expect("evaluator")
        .area()
        .expect("area");
    assert!(close(area, 4.0 * PI * PI * 5.0), "area {area}");
}

#[test]
fn cylinder_faces_area_and_side_membership() {
    let body = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 2.0, Point3::new(0.0, 0.0, 5.0), 2.0)
        .expect("cylinder");
    let side = face_where(&body, |s| matches!(s, Surface::Cylinder(_)));
    let eval = body.face_evaluator(side).expect("evaluator");
    let area = eval.area().expect("area");
    assert!(close(area, 20.0 * PI), "area {area}");
    let on = eval
        .parameter_at_point(Point3::new(2.0, 0.0, 2.5))
        .expect("parameter");
    assert!(eval.is_parameter_on_face(on));
    // The angle (v) wraps by whole turns.
    assert!(eval.is_parameter_on_face(Point2::new(on.x, on.y + 2.0 * PI)));
    let above = eval
        .parameter_at_point(Point3::new(2.0, 0.0, 5.5))
        .expect("parameter");
    assert!(!eval.is_parameter_on_face(above));
    for face in body.faces() {
        if face == side {
            continue;
        }
        let disk = body
            .face_evaluator(face)
            .expect("evaluator")
            .area()
            .expect("area");
        assert!(close(disk, 4.0 * PI), "disk {disk}");
    }
}

#[test]
fn pointed_cone_side_area() {
    let body = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 3.0), 0.0)
        .expect("cone");
    let side = face_where(&body, |s| matches!(s, Surface::Cone(_)));
    let area = body
        .face_evaluator(side)
        .expect("evaluator")
        .area()
        .expect("area");
    assert!(close(area, PI * 10f64.sqrt()), "area {area}");
}

/// The unit sphere bounded by its equator: the upper hemisphere (the loop runs
/// counter-clockwise about +Z, or the other way on a reversed face, so the material
/// stays above it).
fn upper_hemisphere(reversed: bool) -> BRepBody {
    let def = BRepBodyDefinition::create();
    let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("circle");
    let seam = def.create_vertex_definition(Point3::ORIGIN + circle.reference_vector());
    let edge = def.create_edge_definition_by_curve(seam.clone(), seam, Curve3D::Circle(circle));
    def.lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(
            Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).expect("sphere")),
            reversed,
        )
        .loop_definitions()
        .add()
        .b_rep_co_edge_definitions()
        .add(edge, reversed);
    def.create_body().expect("the hemisphere builds")
}

#[test]
fn hemisphere_area_membership_and_range() {
    let body = upper_hemisphere(false);
    let eval = body.face_evaluator(first_face(&body)).expect("evaluator");
    let area = eval.area().expect("area");
    assert!(close(area, 2.0 * PI), "area {area}");
    let pole = eval
        .parameter_at_point(Point3::new(0.0, 0.0, 1.0))
        .expect("pole");
    assert!(eval.is_parameter_on_face(pole));
    let equator = eval
        .parameter_at_point(Point3::new(0.0, 1.0, 0.0))
        .expect("equator");
    assert!(eval.is_parameter_on_face(equator));
    // Latitude is the first parameter: just below the equator is off the face.
    assert!(!eval.is_parameter_on_face(Point2::new(equator.x - 0.1, equator.y)));
    let r = eval.parametric_range();
    let v = eval.v_range();
    assert!(close(r.min.x, 0.0) && close(r.max.x, PI / 2.0), "{r:?}");
    assert!(close(r.min.y, v.start) && close(r.max.y, v.end), "{r:?}");
}

#[test]
fn curvature_does_not_flip_on_a_reversed_face() {
    let (plain, flipped) = (upper_hemisphere(false), upper_hemisphere(true));
    assert!(flipped.is_param_reversed(first_face(&flipped)));
    let uv = Point2::new(0.4, 0.3);
    let a = plain
        .face_evaluator(first_face(&plain))
        .expect("evaluator")
        .curvature(uv)
        .expect("curvature");
    let b = flipped
        .face_evaluator(first_face(&flipped))
        .expect("evaluator")
        .curvature(uv)
        .expect("curvature");
    assert!(close(a.max_curvature, b.max_curvature));
    assert!(close(a.min_curvature, b.min_curvature));
    let na = plain
        .face_evaluator(first_face(&plain))
        .expect("evaluator")
        .normal_at_parameter(uv)
        .expect("normal");
    let nb = flipped
        .face_evaluator(first_face(&flipped))
        .expect("evaluator")
        .normal_at_parameter(uv)
        .expect("normal");
    assert!((na + nb).length() < 1e-12);
}

#[test]
fn occurrence_moves_points_but_not_area_or_membership() {
    let mut body = holed_plate(false);
    let face = first_face(&body);
    let native_uv = body
        .face_evaluator(face)
        .expect("evaluator")
        .parameter_at_point(Point3::new(1.0, 1.0, 0.0))
        .expect("parameter");
    body.set_assembly_transform(Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)));
    let eval = body.face_evaluator(face).expect("evaluator");
    let area = eval.area().expect("area");
    assert!(close(area, 100.0 - 4.0 * PI), "area {area}");
    let p = eval.point_at(native_uv).expect("point");
    assert!(p.distance_to(Point3::new(11.0, 1.0, 0.0)) < 1e-12);
    assert!(eval.is_parameter_on_face(native_uv));
}

/// Through an occurrence translated by (10, 0, 0), the batch parameter lookup moves the
/// world point (10, 0, 0) back to the native origin, while the single-point lookup moves
/// it forward to (20, 0, 0), as the product does. The normal lookups move it back.
#[test]
fn occurrence_parameter_lookups_single_forward_batch_inverse() {
    let mut body = holed_plate(false);
    let face = first_face(&body);
    let (origin_uv, twenty_uv) = {
        let eval = body.face_evaluator(face).expect("evaluator");
        (
            eval.parameter_at_point(Point3::ORIGIN).expect("parameter"),
            eval.parameter_at_point(Point3::new(20.0, 0.0, 0.0))
                .expect("parameter"),
        )
    };
    body.set_assembly_transform(Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)));
    let eval = body.face_evaluator(face).expect("evaluator");
    let world = Point3::new(10.0, 0.0, 0.0);
    let single = eval.parameter_at_point(world).expect("parameter");
    assert!(single.distance_to(twenty_uv) < 1e-12, "{single:?}");
    let mut batch = [Point2::new(0.0, 0.0)];
    eval.parameters_at_points(&[world], &mut batch)
        .expect("parameters");
    assert!(batch[0].distance_to(origin_uv) < 1e-12, "{batch:?}");
    let n = eval.normal_at_point(world).expect("normal");
    assert!((n - Vector3::Z).length() < 1e-12);
}

#[test]
fn geometry_evaluator_has_no_area() {
    assert!(xy_plane().area().is_err());
}

const MAJOR: f64 = 5.0;
const MINOR: f64 = 1.0;

fn torus_surface() -> Surface {
    Surface::Torus(cw_geom::Torus::create(Point3::ORIGIN, Vector3::Z, MAJOR, MINOR).expect("torus"))
}

/// A full circle edge definition with its seam vertex at `center + radius·reference`.
fn circle_edge(
    def: &BRepBodyDefinition,
    center: Point3,
    normal: Vector3,
    radius: f64,
) -> cw_brep::BRepEdgeDefinition {
    let circle = Circle3D::create_by_center(center, normal, radius).expect("circle");
    let seam =
        def.create_vertex_definition(center + circle.reference_vector().normalized() * radius);
    def.create_edge_definition_by_curve(seam.clone(), seam, Curve3D::Circle(circle))
}

/// A torus face with the given loops, each a list of (edge, opposed) uses.
fn torus_face(
    def: &BRepBodyDefinition,
    loops: Vec<Vec<(cw_brep::BRepEdgeDefinition, bool)>>,
) -> BRepBody {
    let face = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(torus_surface(), false);
    for uses in loops {
        let lp = face.loop_definitions().add();
        for (edge, opposed) in uses {
            lp.b_rep_co_edge_definitions().add(edge, opposed);
        }
    }
    def.create_body().expect("the torus face builds")
}

fn torus_area(body: &BRepBody) -> f64 {
    body.face_evaluator(first_face(body))
        .expect("evaluator")
        .area()
        .expect("area")
}

/// The outer half of the tube, between the parallels at z = ±r: 2π²Rr + 4πr².
#[test]
fn torus_band_between_parallels() {
    let def = BRepBodyDefinition::create();
    let top = circle_edge(&def, Point3::new(0.0, 0.0, MINOR), -Vector3::Z, MAJOR);
    let bottom = circle_edge(&def, Point3::new(0.0, 0.0, -MINOR), Vector3::Z, MAJOR);
    let body = torus_face(&def, vec![vec![(top, false)], vec![(bottom, false)]]);
    let area = torus_area(&body);
    let want = 2.0 * PI * PI * MAJOR * MINOR + 4.0 * PI * MINOR * MINOR;
    assert!(close(area, want), "area {area}, want {want}");
    assert!((want - 111.262415).abs() < 1e-6);
}

/// The half of the torus between the meridians at angles 0 and π: 2π²Rr.
#[test]
fn torus_band_between_meridians() {
    let def = BRepBodyDefinition::create();
    let at_zero = circle_edge(&def, Point3::new(MAJOR, 0.0, 0.0), Vector3::Y, MINOR);
    let at_pi = circle_edge(&def, Point3::new(-MAJOR, 0.0, 0.0), Vector3::Y, MINOR);
    let body = torus_face(&def, vec![vec![(at_zero, false)], vec![(at_pi, false)]]);
    let area = torus_area(&body);
    let want = 2.0 * PI * PI * MAJOR * MINOR;
    assert!(close(area, want), "area {area}, want {want}");
}

/// The torus cut open along one meridian and one parallel: one loop of meridian,
/// parallel, meridian reversed and parallel reversed through their shared vertex. The
/// loops wrap both periodic directions and the area is the whole torus, 4π²Rr.
#[test]
fn torus_cut_open_along_a_meridian_and_a_parallel() {
    let def = BRepBodyDefinition::create();
    let corner = def.create_vertex_definition(Point3::new(MAJOR + MINOR, 0.0, 0.0));
    let meridian = def.create_edge_definition_by_curve(
        corner.clone(),
        corner.clone(),
        Curve3D::Circle(
            Circle3D::create_by_center(Point3::new(MAJOR, 0.0, 0.0), Vector3::Y, MINOR)
                .expect("meridian"),
        ),
    );
    let parallel = def.create_edge_definition_by_curve(
        corner.clone(),
        corner,
        Curve3D::Circle(
            Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, MAJOR + MINOR)
                .expect("parallel"),
        ),
    );
    let body = torus_face(
        &def,
        vec![vec![
            (meridian.clone(), false),
            (parallel.clone(), false),
            (meridian, true),
            (parallel, true),
        ]],
    );
    let area = torus_area(&body);
    let want = 4.0 * PI * PI * MAJOR * MINOR;
    assert!(close(area, want), "area {area}, want {want}");
}

/// The point of the torus at major angle `u` and tube angle `v`.
fn torus_point(u: f64, v: f64) -> Point3 {
    let ring = MAJOR + MINOR * v.cos();
    Point3::new(ring * u.cos(), ring * u.sin(), MINOR * v.sin())
}

/// A band winding once around the torus both ways, between the curves v = u and
/// v = u + 1 (each a closed chain of short segments on the torus): 2πRr times the band's
/// tube-angle width, here 2πRr. The segments approximate the curves, so the area agrees
/// to the chord error.
#[test]
fn torus_band_winding_both_ways() {
    const SEGMENTS: usize = 96;
    let def = BRepBodyDefinition::create();
    let chain = |offset: f64, opposed: bool| {
        let verts: Vec<_> = (0..SEGMENTS)
            .map(|k| {
                let u = TAU_F * k as f64 / SEGMENTS as f64;
                def.create_vertex_definition(torus_point(u, u + offset))
            })
            .collect();
        let points: Vec<Point3> = (0..SEGMENTS)
            .map(|k| {
                let u = TAU_F * k as f64 / SEGMENTS as f64;
                torus_point(u, u + offset)
            })
            .collect();
        let mut uses = Vec::new();
        for k in 0..SEGMENTS {
            let j = (k + 1) % SEGMENTS;
            let edge = def.create_edge_definition_by_curve(
                verts[k].clone(),
                verts[j].clone(),
                Curve3D::Line(Line3D::create(points[k], points[j]).expect("segment")),
            );
            uses.push((edge, opposed));
        }
        if opposed {
            uses.reverse();
        }
        uses
    };
    let lower = chain(0.0, false);
    let upper = chain(1.0, true);
    let body = torus_face(&def, vec![lower, upper]);
    let area = torus_area(&body);
    let want = TAU_F * MAJOR * MINOR;
    assert!(
        (area - want).abs() <= 2e-3 * want,
        "area {area}, want {want}"
    );
}

const TAU_F: f64 = 2.0 * PI;

/// A meridian edge at major angle `theta`: a full tube circle, running towards
/// increasing minor angle (the face on its decreasing-θ side) when `rising`.
fn meridian(def: &BRepBodyDefinition, theta: f64, rising: bool) -> cw_brep::BRepEdgeDefinition {
    let radial = Vector3::new(theta.cos(), theta.sin(), 0.0);
    // Counter-clockwise about the normal: normal × radial is the circle's travel at
    // the outer equator, so the travel is +Z when the normal is radial × Z.
    let normal = radial.cross(Vector3::Z);
    let normal = if rising { normal } else { -normal };
    circle_edge(def, Point3::ORIGIN + radial * MAJOR, normal, MINOR)
}

/// A parallel edge at minor angle `phi`, with the face on its +φ side when `face_above`
/// (counter-clockwise seen from +Z on a forward face).
fn parallel(def: &BRepBodyDefinition, phi: f64, face_above: bool) -> cw_brep::BRepEdgeDefinition {
    let normal = if face_above { Vector3::Z } else { -Vector3::Z };
    circle_edge(
        def,
        Point3::new(0.0, 0.0, MINOR * phi.sin()),
        normal,
        MAJOR + MINOR * phi.cos(),
    )
}

fn torus_area_result(body: &BRepBody) -> Result<f64, EvalError> {
    body.face_evaluator(first_face(body))
        .expect("evaluator")
        .area()
}

fn assert_rel(area: f64, want: f64) {
    assert!(
        (area - want).abs() <= 1e-9 * want.abs(),
        "area {area}, want {want}"
    );
}

/// A meridian loop and a parallel loop wrap different directions and cross: the area is
/// the torus boundary integral plus the seam term as it stands, valid face or not.
/// With R = 5 and r = 1, a meridian at θ = π/2 and a parallel at φ = π/2.
#[test]
fn torus_meridian_and_parallel_loops() {
    let quarter = std::f64::consts::FRAC_PI_2;
    let build = |rising: bool, face_above: bool| {
        let def = BRepBodyDefinition::create();
        let m = meridian(&def, quarter, rising);
        let p = parallel(&def, quarter, face_above);
        torus_face(&def, vec![vec![(m, false)], vec![(p, false)]])
    };
    let pi2 = PI * PI;
    assert_rel(
        torus_area_result(&build(true, true)).expect("area"),
        10.0 * pi2 - 2.0 * PI,
    );
    assert!((10.0 * pi2 - 2.0 * PI - 92.412_859).abs() < 1e-6);
    // Above the whole torus (20π²): returned as it is.
    assert_rel(
        torus_area_result(&build(true, false)).expect("area"),
        20.0 * pi2 + 2.0 * PI,
    );
    assert_rel(
        torus_area_result(&build(false, false)).expect("area"),
        10.0 * pi2 + 2.0 * PI,
    );
    // −2π: at or below −1e-12, an internal failure.
    assert_eq!(
        torus_area_result(&build(false, true)),
        Err(EvalError::NoSolution)
    );
}

/// Two meridians (at π/2 and 3π/2) and a parallel (at π/2) in one face: 15π² − 2π when
/// the meridians run opposite ways round the tube, a failure when both run down.
#[test]
fn torus_two_meridians_and_a_parallel() {
    let build = |second_rising: bool| {
        let def = BRepBodyDefinition::create();
        let m1 = meridian(&def, 0.5 * PI, false);
        let m2 = meridian(&def, 1.5 * PI, second_rising);
        let p = parallel(&def, 0.5 * PI, true);
        torus_face(
            &def,
            vec![vec![(m1, false)], vec![(m2, false)], vec![(p, false)]],
        )
    };
    assert_rel(
        torus_area_result(&build(true)).expect("area"),
        15.0 * PI * PI - 2.0 * PI,
    );
    assert_eq!(torus_area_result(&build(false)), Err(EvalError::NoSolution));
}
