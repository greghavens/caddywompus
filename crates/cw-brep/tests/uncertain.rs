//! Differential pins: one test per `UNCERTAIN.md` item, stating the crate's current
//! choice where the reference implementation leaves a behaviour open and what to compare
//! against Fusion. Marked `#[ignore = "needs differential confirmation"]` so the
//! default suite does not depend on unconfirmed behaviour;
//! `cargo test -p cw-brep -- --ignored` runs them.

use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

/// Zero-height `createBox` (§8): only the bottom face is built — one planar face on
/// the plane through the box centre, reversed so its normal is −height, four edges,
/// four vertices, one open shell — and the face is double-sided. The loop starts at
/// (l/2, w/2) and runs to (l/2, −w/2).
#[test]
fn create_box_zero_height_returns_a_double_sided_sheet() {
    use cw_geom::Surface;
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 4.0, 0.0)
        .expect("valid oriented box");
    let body = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("zero height returns a body");
    assert_eq!(body.faces().len(), 1);
    assert_eq!(body.edges().len(), 4);
    assert_eq!(body.vertices().len(), 4);
    let face_id = body.faces()[0];
    assert!(body.is_double_sided(face_id));
    let face = body.face(face_id).expect("the face resolves");
    match &face.surface {
        Surface::Plane(plane) => assert_eq!(plane.unit_normal(), -Vector3::Z),
        _ => panic!("the sheet face is planar"),
    }
    let topo = body.topology();
    let loop_ = topo.loop_(face.loops[0]).expect("the loop");
    let corners: Vec<Point3> = loop_
        .coedges
        .iter()
        .map(|&c| {
            let coedge = topo.coedge(c).expect("the co-edge");
            assert!(coedge.forward, "every co-edge follows its edge");
            let edge = topo.edge(coedge.edge).expect("the edge");
            topo.vertex(edge.start).expect("the vertex").point
        })
        .collect();
    assert_eq!(
        corners,
        vec![
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(1.0, -2.0, 0.0),
            Point3::new(-1.0, -2.0, 0.0),
            Point3::new(-1.0, 2.0, 0.0),
        ]
    );
    assert!(
        !topo
            .is_solid(body.body_id())
            .expect("the solid query succeeds")
    );
    assert!(body.validate().is_empty());
}

/// Sub-tolerance `createBox` sides (§8): a length or width at or below the kernel
/// point tolerance (1e-6, inclusive) raises 3 on `box`; the height is not checked, so
/// any positive height — even 1e-15 — builds the six-face solid.
#[test]
fn create_box_sub_tolerance_dimensions() {
    use cw_brep::error::GenericErrorCode;
    let mgr = TemporaryBRepManager::get();
    let obb = |l: f64, w: f64, h: f64| {
        OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, l, w, h)
            .expect("the oriented box accepts the sizes")
    };
    for (l, w, h) in [(1e-15, 2.0, 6.0), (1e-6, 2.0, 2.0), (2.0, 1e-6, 2.0)] {
        let err = mgr
            .create_box(&obb(l, w, h))
            .expect_err("the side is at or below the tolerance");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `box`");
    }
    let just_over = mgr
        .create_box(&obb(2e-6, 2.0, 2.0))
        .expect("2e-6 is past the tolerance");
    assert_eq!(just_over.faces().len(), 6);
    let flat = mgr
        .create_box(&obb(2.0, 2.0, 1e-15))
        .expect("a tiny positive height builds the solid");
    assert_eq!(flat.faces().len(), 6);
    assert_eq!(flat.edges().len(), 12);
    assert_eq!(flat.vertices().len(), 8);
    assert!(
        flat.topology()
            .is_solid(flat.body_id())
            .expect("the solid query succeeds")
    );
}

/// Pointed-cone apex topology (§8, recorded volume π for (1, 0) at separation 3): two
/// faces (side, base), the base circle plus a degenerate apex edge whose single vertex
/// sits at the second point; the side face lists the base loop first, then the apex
/// loop.
#[test]
fn create_cylinder_or_cone_pointed_cone_apex_pole() {
    let body = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 3.0), 0.0)
        .expect("the pointed cone builds");
    assert_eq!(body.faces().len(), 2);
    assert_eq!(body.edges().len(), 2);
    assert_eq!(body.vertices().len(), 2);
    let poles: Vec<_> = body
        .edges()
        .iter()
        .filter_map(|e| body.edge(*e))
        .filter(|e| e.is_degenerate())
        .collect();
    assert_eq!(poles.len(), 1, "the apex is one degenerate edge");
    let apex = body.vertex(poles[0].start).expect("the apex vertex").point;
    assert_eq!(apex, Point3::new(0.0, 0.0, 3.0));
    let side = body.face(body.faces()[0]).expect("the face resolves");
    assert_eq!(side.loops.len(), 2, "base loop plus the apex loop");
    let topo = body.topology();
    let second_loop = topo.loop_(side.loops[1]).expect("the apex loop");
    assert_eq!(second_loop.coedges.len(), 1);
    let apex_edge = topo
        .edge(topo.coedge(second_loop.coedges[0]).expect("co-edge").edge)
        .expect("edge");
    assert!(apex_edge.is_degenerate());
}

/// Coincident and sub-tolerance points on `createCylinderOrCone`: the kernel refuses
/// points closer than its point tolerance, and the refusal is an internal error
/// (code 2) — 1e-15 apart and identical points alike.
#[test]
fn create_cylinder_or_cone_sub_tolerance_separation() {
    let mgr = TemporaryBRepManager::get();
    for p2 in [Point3::new(0.0, 0.0, 1e-15), Point3::ORIGIN] {
        let err = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, p2, 1.0)
            .expect_err("the kernel refuses the separation");
        assert_eq!(
            err.code(),
            cw_brep::error::GenericErrorCode::InternalValidationError
        );
    }
}

/// `createWireFromCurves` self-intersection rule: a contact counts unless it lies
/// within the kernel point tolerance of an end of both curves, and a positive-length
/// overlap always counts; failures are the kernel's code 3 (no parameter named). Ends
/// within the tolerance join at one vertex and branches are legal. Degenerate curves
/// make no edge: all degenerate is code 3, some degenerate is code 2. An empty list
/// fails validation on `curves`.
#[test]
fn wire_self_intersection_semantics() {
    use cw_brep::error::GenericErrorCode;
    use cw_geom::{Arc3D, Circle3D, Curve3D, Line3D};
    let mgr = TemporaryBRepManager::get();
    let line = |from: (f64, f64, f64), to: (f64, f64, f64)| {
        Curve3D::Line(
            Line3D::create(
                Point3::new(from.0, from.1, from.2),
                Point3::new(to.0, to.1, to.2),
            )
            .expect("valid segment"),
        )
    };
    let kernel_failure = |curves: &[Curve3D]| {
        let err = mgr
            .create_wire_from_curves(curves, false)
            .expect_err("the wire intersects itself");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
        assert!(!err.message().starts_with("a validation failure"));
        mgr.create_wire_from_curves(curves, true)
            .expect("the flag admits the intersection");
    };

    // A chain sharing an endpoint is a junction; the ends share a vertex.
    let chain = [
        line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        line((1.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
    ];
    let (body, _) = mgr
        .create_wire_from_curves(&chain, false)
        .expect("the endpoint-sharing chain builds");
    assert_eq!(body.vertices().len(), 3);
    // Ends 5e-7 apart still join (within the kernel point tolerance).
    let near = [
        line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        line((1.0, 5e-7, 0.0), (1.0, 1.0, 0.0)),
    ];
    let (body, _) = mgr
        .create_wire_from_curves(&near, false)
        .expect("the near-touching chain builds");
    assert_eq!(body.vertices().len(), 3);
    // A Y junction: three edges from one point is a legal branch.
    let branch = [
        line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        line((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        line((0.0, 0.0, 0.0), (-1.0, -1.0, 0.0)),
    ];
    let (body, _) = mgr
        .create_wire_from_curves(&branch, false)
        .expect("the branch builds");
    assert_eq!(body.edges().len(), 3);
    assert_eq!(body.vertices().len(), 4);

    // A T-junction, a collinear overlap, a crossing.
    kernel_failure(&[
        line((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
        line((1.0, -1.0, 0.0), (1.0, 0.0, 0.0)),
    ]);
    kernel_failure(&[
        line((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
        line((1.0, 0.0, 0.0), (3.0, 0.0, 0.0)),
    ]);
    kernel_failure(&[
        line((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
        line((1.0, -1.0, 0.0), (1.0, 1.0, 0.0)),
    ]);
    // A tangency: the segment y = 1 touches the unit circle at (0, 1).
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("a valid circle"),
    );
    kernel_failure(&[line((-1.0, 1.0, 0.0), (1.0, 1.0, 0.0)), circle.clone()]);
    // A tangency between two curved curves: two unit circles touching at (1, 0).
    let other = Curve3D::Circle(
        Circle3D::create_by_center(Point3::new(2.0, 0.0, 0.0), Vector3::Z, 1.0)
            .expect("a valid circle"),
    );
    kernel_failure(&[circle.clone(), other]);
    // Two arcs of one circle overlapping on a quarter turn.
    let arc = |a: f64, b: f64| {
        Curve3D::Arc(
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, a, b)
                .expect("a valid arc"),
        )
    };
    kernel_failure(&[arc(0.0, 3.0), arc(1.5, 4.5)]);
    // Two arcs of one circle meeting end to end: a junction.
    mgr.create_wire_from_curves(&[arc(0.0, 2.0), arc(2.0, 4.0)], false)
        .expect("arcs joined end to end build");
    // A single circle is not checked.
    mgr.create_wire_from_curves(&[circle], false)
        .expect("a single circle builds");

    // Degenerate curves: some → code 2, all → code 3; the empty list fails on
    // `curves`.
    let stub = || {
        cw_nurbs::convert::line_segment(Point3::ORIGIN, Point3::ORIGIN)
            .map(Curve3D::Nurbs)
            .expect("a zero-length NURBS segment")
    };
    let err = mgr
        .create_wire_from_curves(&[line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), stub()], false)
        .expect_err("a degenerate curve among valid ones");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    let err = mgr
        .create_wire_from_curves(&[stub()], false)
        .expect_err("only degenerate curves");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    let err = mgr
        .create_wire_from_curves(&[], false)
        .expect_err("the empty list");
    assert_eq!(err.message(), "a validation failure for `curves`");
}

/// `createHelixWire` conventions: the parameter is the angle in radians, the edge
/// follows the exact helix, a negative pitch descends, a positive taper with a positive
/// pitch widens, the radius may reach or cross the axis, and the kernel refuses an
/// on-axis start, a pitch or turn count at or below its point tolerance, and a
/// non-finite pitch — all code 3.
#[test]
fn helix_conventions() {
    use cw_brep::error::GenericErrorCode;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    let mgr = TemporaryBRepManager::get();
    let start = Point3::new(1.0, 0.0, 0.0);
    let helix = |pitch: f64, turns: f64, taper: f64| {
        mgr.create_helix_wire(Point3::ORIGIN, Vector3::Z, start, pitch, turns, taper)
    };
    let end_of = |body: &cw_brep::BRepBody| -> Point3 {
        let edge = body.edge(body.edges()[0]).expect("the edge resolves");
        let range = edge.curve.parameter_range();
        edge.curve
            .evaluate(range.end, 0)
            .expect("the curve evaluates")
            .point
    };
    let close = |a: Point3, b: Point3| (a - b).length() < 1e-9;

    // The quarter turn: parameter range [0, π/2]; interior points on the exact helix.
    let body = helix(1.0, 0.25, 0.0).expect("the helix builds");
    let edge = body.edge(body.edges()[0]).expect("the edge resolves");
    let range = edge.curve.parameter_range();
    assert!(range.start.abs() < 1e-15);
    assert!((range.end - FRAC_PI_2).abs() < 1e-15);
    for k in 1..16 {
        let t = FRAC_PI_2 * k as f64 / 16.0;
        let p = edge.curve.evaluate(t, 0).expect("evaluates").point;
        let exact = Point3::new(t.cos(), t.sin(), t / std::f64::consts::TAU);
        assert!(close(p, exact), "t {t}: {p:?} vs {exact:?}");
    }
    let mid = edge.curve.evaluate(FRAC_PI_4, 0).expect("evaluates").point;
    assert!(close(
        mid,
        Point3::new(FRAC_PI_4.cos(), FRAC_PI_4.sin(), 0.125)
    ));
    assert!(close(end_of(&body), Point3::new(0.0, 1.0, 0.25)));

    // A start offset along the axis shifts the parameter: h = 0.5 at pitch 1 starts
    // at π.
    let raised = mgr
        .create_helix_wire(
            Point3::ORIGIN,
            Vector3::Z,
            Point3::new(1.0, 0.0, 0.5),
            1.0,
            0.25,
            0.0,
        )
        .expect("the raised helix builds");
    let edge = raised.edge(raised.edges()[0]).expect("the edge resolves");
    let range = edge.curve.parameter_range();
    assert!((range.start - std::f64::consts::PI).abs() < 1e-15);
    assert!(close(end_of(&raised), Point3::new(0.0, 1.0, 0.75)));

    // A negative pitch descends.
    let body = helix(-1.0, 0.25, 0.0).expect("a negative pitch builds");
    assert!(close(end_of(&body), Point3::new(0.0, 1.0, -0.25)));

    // Taper over one full turn at pitch 1: +π/4 widens to radius 2, −π/4 reaches the
    // axis, −atan 2 crosses it to radius −1.
    let body = helix(1.0, 1.0, FRAC_PI_4).expect("the widening helix builds");
    assert!(close(end_of(&body), Point3::new(2.0, 0.0, 1.0)));
    let body = helix(1.0, 1.0, -FRAC_PI_4).expect("the narrowing helix builds");
    assert!(close(end_of(&body), Point3::new(0.0, 0.0, 1.0)));
    let body = helix(1.0, 1.0, -(2.0f64.atan())).expect("the crossing helix builds");
    assert!(close(end_of(&body), Point3::new(-1.0, 0.0, 1.0)));

    // The kernel refusals: an on-axis start, a pitch or turn count at or below the
    // tolerance, a non-finite pitch.
    let on_axis = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, Point3::ORIGIN, 1.0, 0.25, 0.0)
        .expect_err("an on-axis start fails");
    assert_eq!(on_axis.code(), GenericErrorCode::BadApiCallError);
    for (pitch, turns) in [(5e-7, 1.0), (1.0, 5e-7), (f64::NAN, 0.25)] {
        let err = helix(pitch, turns, 0.0).expect_err("the kernel refuses");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    }
    helix(2e-6, 1.0, 0.0).expect("a pitch just past the tolerance builds");
}

/// `planeIntersection`: the kernel's disk spans the body's whole box diagonal, so the
/// section equals the section by the infinite plane — free edges only, in the body's
/// face order, each running along `plane normal × outward face normal`. A face lying
/// in the plane contributes its boundary; a plane touching the body only at a point
/// has no section and raises code 2.
#[test]
fn plane_intersection_section_conventions() {
    use cw_brep::error::GenericErrorCode;
    use cw_geom::{Curve3D, Plane};
    use cw_math::eval::CurveEvaluator;
    let mgr = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
        .expect("valid oriented box");
    let box_body = mgr.create_box(&obb).expect("the box builds");

    // x = 0.5 with normal +X: four lines; the edge on the +Y face runs toward +Z.
    let plane = Plane::create(Point3::new(0.5, 0.0, 0.0), Vector3::X).expect("valid plane");
    let section = mgr
        .plane_intersection(&box_body, &plane)
        .expect("the section builds");
    assert_eq!(section.edges().len(), 4);
    assert!(section.faces().is_empty());
    let mut on_plus_y = 0;
    for id in section.edges() {
        let edge = section.edge(id).expect("the edge resolves");
        let Curve3D::Line(line) = &edge.curve else {
            panic!("every box section edge is a line");
        };
        let (a, b) = (line.start_point(), line.end_point());
        assert!((a.x - 0.5).abs() < 1e-12 && (b.x - 0.5).abs() < 1e-12);
        if (a.y - 1.0).abs() < 1e-12 && (b.y - 1.0).abs() < 1e-12 {
            on_plus_y += 1;
            assert!((a.z + 1.0).abs() < 1e-12 && (b.z - 1.0).abs() < 1e-12);
        }
    }
    assert_eq!(on_plus_y, 1);

    // The plane x = 1 holds the +X face: its four boundary edges, each once.
    let plane = Plane::create(Point3::new(1.0, 0.0, 0.0), Vector3::X).expect("valid plane");
    let section = mgr
        .plane_intersection(&box_body, &plane)
        .expect("the face section builds");
    assert_eq!(section.edges().len(), 4);

    // A sphere sectioned at z = 0.5: one closed circle running counter-clockwise
    // about +Z.
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    let plane = Plane::create(Point3::new(0.0, 0.0, 0.5), Vector3::Z).expect("valid plane");
    let section = mgr
        .plane_intersection(&sphere, &plane)
        .expect("the section builds");
    assert_eq!(section.edges().len(), 1);
    assert!(section.faces().is_empty());
    let edge = section.edge(section.edges()[0]).expect("the edge");
    let range = edge.curve.parameter_range();
    let d = edge
        .curve
        .evaluate(range.start, 1)
        .expect("the circle evaluates");
    let radial = d.point - Point3::new(0.0, 0.0, 0.5);
    assert!(radial.cross(d.d1).z > 0.0, "the circle turns about +Z");

    // The tangent plane z = 1 touches the sphere at one point: code 2.
    let plane = Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::Z).expect("valid plane");
    let err = mgr
        .plane_intersection(&sphere, &plane)
        .expect_err("a point contact has no section");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
}

/// `createFaceFromPlanarWires` input rules: an empty list fails validation on
/// `wireBodies`; an open chain, non-coplanar wires, a self-crossing wire and two
/// touching wires are the kernel's code-3 refusals (no parameter named). Two nested
/// squares make one double-sided face with the hole loop first.
#[test]
fn face_from_planar_wires_input_rules() {
    use cw_brep::error::GenericErrorCode;
    use cw_geom::{Circle3D, Curve3D, Line3D};
    let mgr = TemporaryBRepManager::get();
    let line = |from: Point3, to: Point3| -> Curve3D {
        Curve3D::Line(Line3D::create(from, to).expect("a valid segment"))
    };
    let refused = |bodies: &[cw_brep::BRepBody]| {
        let err = mgr
            .create_face_from_planar_wires(bodies)
            .expect_err("the kernel refuses");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
        assert!(!err.message().starts_with("a validation failure"));
    };
    let circle = |center: Point3, normal: Vector3, r: f64| {
        mgr.create_wire_from_curves(
            &[Curve3D::Circle(
                Circle3D::create_by_center(center, normal, r).expect("a valid circle"),
            )],
            false,
        )
        .expect("the circle wire builds")
        .0
    };
    let square = |h: f64| {
        let c = [
            Point3::new(-h, -h, 0.0),
            Point3::new(h, -h, 0.0),
            Point3::new(h, h, 0.0),
            Point3::new(-h, h, 0.0),
        ];
        mgr.create_wire_from_curves(
            &[
                line(c[0], c[1]),
                line(c[1], c[2]),
                line(c[2], c[3]),
                line(c[3], c[0]),
            ],
            false,
        )
        .expect("the square wire builds")
        .0
    };

    let err = mgr
        .create_face_from_planar_wires(&[])
        .expect_err("the empty list fails");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `wireBodies`");

    // An open chain.
    let chain = mgr
        .create_wire_from_curves(
            &[
                line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
                line(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)),
            ],
            false,
        )
        .expect("the open chain builds as a wire")
        .0;
    refused(&[chain]);
    // A circle in the XY plane and one in the XZ plane.
    refused(&[
        circle(Point3::ORIGIN, Vector3::Z, 1.0),
        circle(Point3::new(5.0, 0.0, 0.0), Vector3::Y, 1.0),
    ]);
    // Parallel planes 1e-5 apart are not coplanar either.
    refused(&[
        circle(Point3::ORIGIN, Vector3::Z, 3.0),
        circle(Point3::new(0.0, 0.0, 1e-5), Vector3::Z, 1.0),
    ]);
    // The bowtie (0,0)-(2,0)-(0,2)-(2,2)-(0,0), crossing at (1,1).
    let bowtie = mgr
        .create_wire_from_curves(
            &[
                line(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)),
                line(Point3::new(2.0, 0.0, 0.0), Point3::new(0.0, 2.0, 0.0)),
                line(Point3::new(0.0, 2.0, 0.0), Point3::new(2.0, 2.0, 0.0)),
                line(Point3::new(2.0, 2.0, 0.0), Point3::ORIGIN),
            ],
            true,
        )
        .expect("the self-crossing loop builds with self-intersections allowed")
        .0;
    refused(&[bowtie]);
    // Two unit circles with centres 2 apart touch at one point.
    refused(&[
        circle(Point3::ORIGIN, Vector3::Z, 1.0),
        circle(Point3::new(2.0, 0.0, 0.0), Vector3::Z, 1.0),
    ]);

    // Nested squares: one face, the hole loop first, double-sided, on the first
    // wire's plane.
    let sheet = mgr
        .create_face_from_planar_wires(&[square(2.0), square(1.0)])
        .expect("the nested squares make the sheet");
    assert_eq!(sheet.faces().len(), 1);
    let face_id = sheet.faces()[0];
    assert!(sheet.is_double_sided(face_id));
    let face = sheet.face(face_id).expect("the face resolves");
    assert_eq!(face.loops.len(), 2);
    let topo = sheet.topology();
    let first_loop = topo.loop_(face.loops[0]).expect("the hole loop");
    let first_edge = topo
        .edge(topo.coedge(first_loop.coedges[0]).expect("co-edge").edge)
        .expect("edge");
    let p = topo.vertex(first_edge.start).expect("vertex").point;
    assert!(p.x.abs() <= 1.0 + 1e-12 && p.y.abs() <= 1.0 + 1e-12);
    let bb = sheet.bounding_box();
    assert_eq!(bb.min, Point3::new(-2.0, -2.0, 0.0));
    assert_eq!(bb.max, Point3::new(2.0, 2.0, 0.0));
}

/// Silhouette curve sets and order (§8 `createSilhouetteCurves`): a cylinder or
/// cone viewed across its axis gives its two generator lines, the one on the
/// `axis × view` side first, running along the axis; viewed along the axis it
/// gives none. A torus viewed along its axis gives the circles of radius
/// major ± minor. A plane gives no curves whatever the view. The view-direction
/// checks run in two stages: the API's 1e-12 and the kernel's 1e-6.
#[test]
fn silhouette_tolerance_and_order() {
    use cw_brep::error::GenericErrorCode;
    use cw_math::eval::CurveEvaluator;
    let mgr = TemporaryBRepManager::get();

    // Cylinder across its axis: two lines, +Y first.
    let cyl = mgr
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.0,
            Point3::new(0.0, 0.0, 2.0),
            1.0,
        )
        .expect("the cylinder builds");
    let out = mgr
        .create_silhouette_curves(&cyl, cyl.faces()[0], Vector3::X, true)
        .expect("the silhouette builds");
    assert_eq!(out.edges().len(), 2);
    let first = out.edge(out.edges()[0]).expect("the first edge");
    let range = first.curve.parameter_range();
    let first_start = first
        .curve
        .evaluate(range.start, 0)
        .expect("evaluates")
        .point;
    assert!(
        (first_start.y - 1.0).abs() < 1e-12,
        "the first line sits at +Y, got {first_start:?}"
    );

    // The −X view: the same two lines, the −Y one first (the line on the
    // `axis × view` side leads).
    let neg = mgr
        .create_silhouette_curves(&cyl, cyl.faces()[0], Vector3::new(-1.0, 0.0, 0.0), true)
        .expect("the −X view builds");
    assert_eq!(neg.edges().len(), 2);
    let first = neg.edge(neg.edges()[0]).expect("the first edge");
    let range = first.curve.parameter_range();
    let start = first
        .curve
        .evaluate(range.start, 0)
        .expect("evaluates")
        .point;
    assert!(
        (start.y + 1.0).abs() < 1e-12,
        "the first line sits at −Y, got {start:?}"
    );

    // Viewed along its axis the cylinder has no silhouette: an empty body.
    let axial = mgr
        .create_silhouette_curves(&cyl, cyl.faces()[0], Vector3::Z, true)
        .expect("the axial view builds");
    assert!(axial.edges().is_empty() && axial.faces().is_empty());

    // The cone: its two generator lines, +Y first, from the base to the top.
    let cone = mgr
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 0.5)
        .expect("the cone builds");
    let cone_out = mgr
        .create_silhouette_curves(&cone, cone.faces()[0], Vector3::X, true)
        .expect("the cone call builds");
    assert_eq!(cone_out.edges().len(), 2);
    let ends: Vec<(Point3, Point3)> = cone_out
        .edges()
        .iter()
        .map(|&e| {
            let c = &cone_out.edge(e).expect("edge").curve;
            let r = c.parameter_range();
            (
                c.evaluate(r.start, 0).expect("evaluates").point,
                c.evaluate(r.end, 0).expect("evaluates").point,
            )
        })
        .collect();
    assert!(ends[0].0.distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-9);
    assert!(ends[0].1.distance_to(Point3::new(0.0, 0.5, 2.0)) < 1e-9);
    assert!(ends[1].0.distance_to(Point3::new(0.0, -1.0, 0.0)) < 1e-9);
    assert!(ends[1].1.distance_to(Point3::new(0.0, -0.5, 2.0)) < 1e-9);

    // The torus viewed along its axis: circles of radius major ± minor.
    let torus = mgr
        .create_torus(Point3::ORIGIN, Vector3::Z, 2.0, 0.5)
        .expect("the torus builds");
    let torus_out = mgr
        .create_silhouette_curves(&torus, torus.faces()[0], Vector3::Z, true)
        .expect("the torus call builds");
    let mut radii: Vec<f64> = torus_out
        .edges()
        .iter()
        .map(|&e| match &torus_out.edge(e).expect("edge").curve {
            cw_geom::Curve3D::Circle(c) => c.radius(),
            other => panic!("expected a circle, got {other:?}"),
        })
        .collect();
    radii.sort_by(f64::total_cmp);
    assert_eq!(radii.len(), 2);
    assert!((radii[0] - 1.5).abs() < 1e-12 && (radii[1] - 2.5).abs() < 1e-12);

    // A box face viewed edge-on: a plane has no silhouette.
    let obb = OrientedBoundingBox3D::create(
        Point3::new(0.5, 0.5, 0.5),
        Vector3::X,
        Vector3::Y,
        1.0,
        1.0,
        1.0,
    )
    .expect("valid oriented box");
    let box_body = mgr.create_box(&obb).expect("the box builds");
    let edge_on = mgr
        .create_silhouette_curves(&box_body, box_body.faces()[5], Vector3::Y, true)
        .expect("the edge-on call builds");
    assert!(edge_on.edges().is_empty() && edge_on.faces().is_empty());

    // Two-stage direction: L ≤ 1e-12 fails at the API (`viewDirection`);
    // 1e-12 < L ≤ 1e-6 passes the API and fails in the kernel (code 3, the
    // mapped kernel message).
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    let face = sphere.faces()[0];
    let api_err = mgr
        .create_silhouette_curves(&sphere, face, Vector3::new(1e-12, 0.0, 0.0), true)
        .expect_err("the sub-gTol direction fails at the API");
    assert_eq!(api_err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(
        api_err.message(),
        "a validation failure for `viewDirection`"
    );
    let kernel_err = mgr
        .create_silhouette_curves(&sphere, face, Vector3::new(1e-6, 0.0, 0.0), true)
        .expect_err("the kernel-stage direction fails");
    assert_eq!(kernel_err.code(), GenericErrorCode::BadApiCallError);
    assert_ne!(
        kernel_err.message(),
        "a validation failure for `viewDirection`"
    );
}

/// Outline tolerance (§8 `createProjectedBodyOutline`): `tolerance` passes
/// through to the kernel, where a value at or below zero, or below the floor (the
/// larger of 2e-6 and 1e-5 of the body's box diagonal), selects the default of a
/// thousandth of the diagonal. Straight and parallel-circle outlines are exact at
/// every tolerance; a curved silhouette that is neither is replaced by straight
/// segments and reported as an approximation.
#[test]
fn outline_tolerance_passthrough() {
    use cw_geom::Plane;
    let mgr = TemporaryBRepManager::get();
    let plane = Plane::create(Point3::ORIGIN, Vector3::Z).expect("valid plane");
    let tolerances = [-1.0, 0.0, 1e-9, 1e-6, 2e-6];

    // The straight outline: one rectangle at every tolerance.
    let obb = OrientedBoundingBox3D::create(
        Point3::new(1.0, 2.0, 3.0),
        Vector3::X,
        Vector3::Y,
        2.0,
        4.0,
        6.0,
    )
    .expect("valid oriented box");
    let box_body = mgr.create_box(&obb).expect("the box builds");
    for tol in tolerances {
        let (outline, approximation) = mgr
            .create_projected_body_outline(&box_body, &plane, tol)
            .expect("the outline builds");
        assert!(!approximation);
        assert_eq!(outline.faces().len(), 1);
        assert_eq!(outline.edges().len(), 4);
    }

    // The circular outline: the same great-circle face at every tolerance.
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    for tol in tolerances {
        let (outline, approximation) = mgr
            .create_projected_body_outline(&sphere, &plane, tol)
            .expect("the outline builds");
        assert!(!approximation);
        assert_eq!(outline.faces().len(), 1);
        assert_eq!(outline.edges().len(), 1);
    }

    // An oblique torus: its silhouette loops are freeform, so the projected
    // outline is made of straight segments and flagged as an approximation.
    let torus = mgr
        .create_torus(Point3::ORIGIN, Vector3::Z, 2.0, 0.5)
        .expect("the torus builds");
    let tilted = Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 1.0)).expect("valid plane");
    let (outline, approximation) = mgr
        .create_projected_body_outline(&torus, &tilted, 0.0)
        .expect("the torus outline builds");
    assert!(approximation);
    assert!(outline.edges().len() > 2);
}

/// `imprintOverlapBodies` pairing, tolerance and operand classes (UNCERTAIN
/// item 29): §8 records the four out arrays as parallel but not the pairing
/// rule, the reported face per pair, or how `tolerance` applies. The crate's
/// current choices, pinned here: pairs are enumerated in operand face-index
/// order (body one's faces major, body two's minor) and the arrays are
/// deterministic across runs; each pair reports one cell per side (the first
/// split cell strictly inside the other operand, with
/// `imprintCoincidentEdges` the first cell with a vertex on the other
/// operand's boundary, else the face's first cell). The tolerance replaces the
/// kernel point tolerance as the coincidence threshold: a 1e-6 gap between the
/// facing coplanar faces pairs at tolerance 1e-3 (and its facing edges then
/// coincide) but not at the default 0.0; a negative or NaN tolerance falls
/// back to the default. Touching bodies report no face pairs with the flag
/// off but the shared square's four coincident edges; with the flag on the
/// shared square plus the four edge-touching side-face pairs report (five
/// pairs) and nothing splits. A face-less operand gives a copy with empty
/// arrays. Compare against Fusion: the pair order, the reported-cell choice,
/// the tolerance semantics and the touching/non-solid cases.
#[test]
#[ignore = "needs differential confirmation"]
fn imprint_pairing_and_tolerance_conventions() {
    use cw_brep::ImprintOutput;
    use cw_geom::{Curve3D, Line3D};
    let mgr = TemporaryBRepManager::get();
    let box_at = |center: Point3| {
        mgr.create_box(
            &OrientedBoundingBox3D::create(center, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
                .expect("valid oriented box"),
        )
        .expect("the box builds")
    };

    // Deterministic, parallel pairing on a volume overlap (A spans x ∈ [-1, 1],
    // B spans x ∈ [0, 2]).
    let a = box_at(Point3::ORIGIN);
    let b = box_at(Point3::new(1.0, 0.0, 0.0));
    let first: ImprintOutput = mgr
        .imprint_overlap_bodies(Some(&a), Some(&b), false, 0.0)
        .expect("the imprint builds");
    let second = mgr
        .imprint_overlap_bodies(Some(&a), Some(&b), false, 0.0)
        .expect("the imprint builds again");
    assert!(!first.overlapping_faces_one.is_empty());
    assert_eq!(
        first.overlapping_faces_one.len(),
        first.overlapping_faces_two.len()
    );
    // The crate's order: the same operand faces pair in the same order across
    // runs, and the reported cells are the same faces.
    assert_eq!(first.overlapping_faces_one, second.overlapping_faces_one);
    assert_eq!(first.overlapping_faces_two, second.overlapping_faces_two);

    // The tolerance is the coincidence threshold: B sits 1e-6 away from A's
    // +X face (B spans x ∈ [1 + 1e-6, 3 + 1e-6]), so the facing coplanar
    // faces are coplanar only within a tolerance.
    let near = box_at(Point3::new(2.0 + 1e-6, 0.0, 0.0));
    let at_default = mgr
        .imprint_overlap_bodies(Some(&a), Some(&near), true, 0.0)
        .expect("the default tolerance builds");
    assert!(at_default.overlapping_faces_one.is_empty());
    assert!(at_default.overlapping_edges_one.is_empty());
    let within_tol = mgr
        .imprint_overlap_bodies(Some(&a), Some(&near), true, 1e-3)
        .expect("the 1e-3 tolerance builds");
    assert_eq!(within_tol.overlapping_faces_one.len(), 1);
    assert_eq!(within_tol.overlapping_faces_two.len(), 1);
    // The facing square's four edges now coincide within 1e-6 ≤ 1e-3.
    assert_eq!(within_tol.overlapping_edges_one.len(), 4);
    assert_eq!(
        within_tol.overlapping_edges_one.len(),
        within_tol.overlapping_edges_two.len()
    );
    // The flag still gates the coplanar pair: off, the gap is irrelevant.
    let flag_off = mgr
        .imprint_overlap_bodies(Some(&a), Some(&near), false, 1e-3)
        .expect("the flag-off imprint builds");
    assert!(flag_off.overlapping_faces_one.is_empty());
    // A negative or non-finite tolerance falls back to the kernel default.
    let negative = mgr
        .imprint_overlap_bodies(Some(&a), Some(&near), true, -1.0)
        .expect("the negative tolerance builds");
    assert!(negative.overlapping_faces_one.is_empty());
    let nan_tol = mgr
        .imprint_overlap_bodies(Some(&a), Some(&near), true, f64::NAN)
        .expect("the NaN tolerance builds");
    assert!(nan_tol.overlapping_faces_one.is_empty());

    // Touching bodies (B spans x ∈ [1, 3]): no volume overlap. The flag off,
    // the grazing transverse pairs are excluded and only the shared square's
    // four edges coincide; the flag on, the shared square pairs with its two
    // coincident faces and the four side-face pairs share one edge each.
    let touching = box_at(Point3::new(2.0, 0.0, 0.0));
    let off = mgr
        .imprint_overlap_bodies(Some(&a), Some(&touching), false, 0.0)
        .expect("the flag-off imprint builds");
    assert!(off.overlapping_faces_one.is_empty());
    assert_eq!(off.overlapping_edges_one.len(), 4);
    let on = mgr
        .imprint_overlap_bodies(Some(&a), Some(&touching), true, 0.0)
        .expect("the flag-on imprint builds");
    assert_eq!(on.overlapping_faces_one.len(), 5);
    assert_eq!(on.overlapping_faces_two.len(), 5);
    // Nothing splits: the coplanar cuts are the faces' own boundary edges.
    assert_eq!(on.body_one.faces().len(), 6);
    assert_eq!(on.body_two.faces().len(), 6);

    // A face-less operand: a copy with empty arrays (the crate's choice for
    // the non-solid operand class).
    let wire = mgr
        .create_wire_from_curves(
            &[Curve3D::Line(
                Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                    .expect("a valid segment"),
            )],
            false,
        )
        .expect("the wire builds");
    let out = mgr
        .imprint_overlap_bodies(Some(&wire.0), Some(&a), false, 0.0)
        .expect("the face-less operand imprints");
    assert!(out.overlapping_faces_one.is_empty() && out.overlapping_faces_two.is_empty());
    assert!(out.overlapping_edges_one.is_empty() && out.overlapping_edges_two.is_empty());
    assert!(out.body_one.faces().is_empty());
    assert_eq!(out.body_two.faces().len(), 6);
}

/// A planar face on the XY plane through the origin.
fn xy_plane() -> cw_geom::Surface {
    cw_geom::Plane::create(Point3::ORIGIN, Vector3::Z)
        .map(cw_geom::Surface::Plane)
        .expect("valid plane")
}

/// A straight edge definition between two new vertex definitions.
fn straight_edge(
    def: &cw_brep::BRepBodyDefinition,
    a: (f64, f64),
    b: (f64, f64),
) -> cw_brep::BRepEdgeDefinition {
    let from = Point3::new(a.0, a.1, 0.0);
    let to = Point3::new(b.0, b.1, 0.0);
    def.create_edge_definition_by_curve(
        def.create_vertex_definition(from),
        def.create_vertex_definition(to),
        cw_geom::Curve3D::Line(cw_geom::Line3D::create(from, to).expect("valid segment")),
    )
}

/// The points a loop visits, in co-edge order (each co-edge's start).
fn loop_points(body: &cw_brep::BRepBody, loop_id: cw_topology::LoopId) -> Vec<Point3> {
    let topo = body.topology();
    topo.loop_coedges(loop_id)
        .iter()
        .map(|&c| {
            let coedge = topo.coedge(c).expect("co-edge");
            let edge = topo.edge(coedge.edge).expect("edge");
            let v = if coedge.forward { edge.start } else { edge.end };
            topo.vertex(v).expect("vertex").point
        })
        .collect()
}

/// The signed XY area of a polygon (positive counter-clockwise about +Z).
fn xy_area(points: &[Point3]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|k| {
            let (a, b) = (points[k], points[(k + 1) % n]);
            a.x * b.y - b.x * a.y
        })
        .sum::<f64>()
        / 2.0
}

/// The area of a planar XY face from its loops: the outer loop's area less its holes'.
fn xy_face_area(body: &cw_brep::BRepBody, face: cw_topology::FaceId) -> f64 {
    body.face(face)
        .expect("face")
        .loops
        .iter()
        .map(|&l| xy_area(&loop_points(body, l)))
        .sum()
}

/// A face whose hole loop is defined before its outer loop (and a second case with the
/// outer loop clockwise): the converter makes the loop of largest area the outer loop,
/// puts it first, runs it counter-clockwise about the face normal and runs the hole
/// clockwise — turning a loop round reverses its co-edges and flips their directions.
/// The flag `doFullHealing` changes nothing.
#[test]
fn outer_loop_comes_first_counter_clockwise() {
    use cw_brep::BRepBodyDefinition;

    let square = |lo: f64, hi: f64, clockwise: bool| {
        let mut sides = vec![
            ((lo, lo), (hi, lo)),
            ((hi, lo), (hi, hi)),
            ((hi, hi), (lo, hi)),
            ((lo, hi), (lo, lo)),
        ];
        if clockwise {
            sides = sides.into_iter().rev().map(|(a, b)| (b, a)).collect();
        }
        sides
    };
    for (outer_clockwise, healing) in [(false, true), (true, true), (false, false)] {
        let def = BRepBodyDefinition::create();
        assert!(def.set_do_full_healing(healing));
        let face = def
            .lump_definitions()
            .add()
            .shell_definitions()
            .add()
            .face_definitions()
            .add(xy_plane(), false);
        let hole = face.loop_definitions().add();
        for (a, b) in square(0.25, 0.75, false) {
            hole.b_rep_co_edge_definitions()
                .add(straight_edge(&def, a, b), false);
        }
        let outer = face.loop_definitions().add();
        for (a, b) in square(0.0, 1.0, outer_clockwise) {
            outer
                .b_rep_co_edge_definitions()
                .add(straight_edge(&def, a, b), false);
        }
        let body = def.create_body().expect("the build succeeds");
        assert!(def.outcome_info().is_empty());
        assert_eq!(body.edges().len(), 8);
        assert_eq!(body.vertices().len(), 8);
        let face_id = body.faces()[0];
        let loops = body.face(face_id).expect("the face").loops.clone();
        assert_eq!(loops.len(), 2);
        let first = loop_points(&body, loops[0]);
        assert!(first.contains(&Point3::new(1.0, 1.0, 0.0)), "outer first");
        assert!(xy_area(&first) > 0.0, "outer counter-clockwise");
        assert!(
            xy_area(&loop_points(&body, loops[1])) < 0.0,
            "hole clockwise"
        );
        // The hole was defined counter-clockwise: every co-edge now runs against its
        // edge. The clockwise outer loop was turned round the same way.
        for (l, opposed) in [(loops[1], true), (loops[0], outer_clockwise)] {
            for &c in body.topology().loop_coedges(l) {
                assert_eq!(
                    body.topology().coedge(c).expect("co-edge").forward,
                    !opposed
                );
            }
        }
        assert!((xy_face_area(&body, face_id) - 0.75).abs() < 1e-9);
    }
}

/// Two collinear mergeable edges on one loop fuse into one edge; marking both not
/// mergeable keeps them apart; two coplanar faces sharing an edge never merge.
#[test]
fn mergeable_collinear_edges_fuse() {
    use cw_brep::BRepBodyDefinition;

    let build = |mergeable: bool| {
        let def = BRepBodyDefinition::create();
        let loop_def = def
            .lump_definitions()
            .add()
            .shell_definitions()
            .add()
            .face_definitions()
            .add(xy_plane(), false)
            .loop_definitions()
            .add();
        let e1 = straight_edge(&def, (0.0, 0.0), (0.5, 0.0));
        let e2 = straight_edge(&def, (0.5, 0.0), (1.0, 0.0));
        assert!(e1.is_mergeable() && e2.is_mergeable(), "the default");
        assert!(e1.set_is_mergeable(mergeable) && e2.set_is_mergeable(mergeable));
        for e in [
            e1,
            e2,
            straight_edge(&def, (1.0, 0.0), (1.0, 1.0)),
            straight_edge(&def, (1.0, 1.0), (0.0, 1.0)),
            straight_edge(&def, (0.0, 1.0), (0.0, 0.0)),
        ] {
            loop_def.b_rep_co_edge_definitions().add(e, false);
        }
        def.create_body().expect("the build succeeds")
    };
    let body = build(true);
    assert_eq!(body.faces().len(), 1);
    assert_eq!(body.edges().len(), 4);
    assert_eq!(body.vertices().len(), 4);
    let bottom = body
        .edges()
        .into_iter()
        .filter_map(|e| body.edge(e))
        .find(|e| {
            let p = body.vertex(e.start).expect("vertex").point;
            let q = body.vertex(e.end).expect("vertex").point;
            p.y == 0.0 && q.y == 0.0
        })
        .expect("the bottom edge");
    assert_eq!(
        body.vertex(bottom.start).expect("vertex").point,
        Point3::ORIGIN
    );
    assert_eq!(
        body.vertex(bottom.end).expect("vertex").point,
        Point3::new(1.0, 0.0, 0.0)
    );
    assert!((xy_face_area(&body, body.faces()[0]) - 1.0).abs() < 1e-12);
    assert!(body.validate().is_empty());
    assert_eq!(build(false).edges().len(), 5);

    // Two coplanar unit squares sharing an edge: two faces whatever the flags.
    let def = BRepBodyDefinition::create();
    let shell = def.lump_definitions().add().shell_definitions().add();
    let v = |x: f64, y: f64| def.create_vertex_definition(Point3::new(x, y, 0.0));
    let (a, b, c, d, e, f) = (
        v(0.0, 0.0),
        v(1.0, 0.0),
        v(2.0, 0.0),
        v(2.0, 1.0),
        v(1.0, 1.0),
        v(0.0, 1.0),
    );
    let edge = |p: &cw_brep::BRepVertexDefinition, q: &cw_brep::BRepVertexDefinition| {
        def.create_edge_definition_by_curve(
            p.clone(),
            q.clone(),
            cw_geom::Curve3D::Line(
                cw_geom::Line3D::create(p.position(), q.position()).expect("valid segment"),
            ),
        )
    };
    let shared = edge(&b, &e);
    let left = shell
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add();
    for (x, opposed) in [
        (edge(&a, &b), false),
        (shared.clone(), false),
        (edge(&e, &f), false),
        (edge(&f, &a), false),
    ] {
        left.b_rep_co_edge_definitions().add(x, opposed);
    }
    let right = shell
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add();
    for (x, opposed) in [
        (edge(&b, &c), false),
        (edge(&c, &d), false),
        (edge(&d, &e), false),
        (shared, true),
    ] {
        right.b_rep_co_edge_definitions().add(x, opposed);
    }
    let body = def.create_body().expect("the build succeeds");
    assert_eq!(body.faces().len(), 2);
}

/// `doFullHealing` never reaches the converter: an open single-edge loop gives the same
/// entries — body identifier, error in face data, failed import — with the flag either
/// way, and the setter always returns true.
#[test]
fn full_healing_changes_nothing() {
    use cw_brep::BRepBodyDefinition;

    let def = BRepBodyDefinition::create();
    assert!(def.do_full_healing(), "the default is true");
    let loop_def = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add();
    let v0 = def.create_vertex_definition(Point3::ORIGIN);
    let v2 = def.create_vertex_definition(Point3::new(2.0, 0.0, 0.0));
    let open = def.create_edge_definition_by_curve(
        v0,
        v2,
        cw_geom::Curve3D::Line(
            cw_geom::Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                .expect("valid segment"),
        ),
    );
    loop_def.b_rep_co_edge_definitions().add(open, false);
    let expected = vec![
        r#"{"description":"body ID","entityID":"unknown","code":4}"#.to_string(),
        r#"{"description":"error in face data","entityID":"unknown","code":13}"#.to_string(),
        r#"{"description":"failed to import body","entityID":"unknown","code":40}"#.to_string(),
    ];
    for flag in [true, false] {
        assert!(def.set_do_full_healing(flag));
        assert!(def.create_body().is_none());
        assert_eq!(def.outcome_info(), expected);
    }
}

/// A shell's wire edges become free edges of the body after the loop edges; a shell
/// holding only wire edges builds a wire body; wire edges carry the −1 id.
#[test]
fn wire_definitions_become_free_edges() {
    use cw_brep::BRepBodyDefinition;

    let def = BRepBodyDefinition::create();
    let shell = def.lump_definitions().add().shell_definitions().add();
    let loop_def = shell
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add();
    for (a, b) in [
        ((0.0, 0.0), (1.0, 0.0)),
        ((1.0, 0.0), (1.0, 1.0)),
        ((1.0, 1.0), (0.0, 1.0)),
        ((0.0, 1.0), (0.0, 0.0)),
    ] {
        loop_def
            .b_rep_co_edge_definitions()
            .add(straight_edge(&def, a, b), false);
    }
    let segment = |a: Point3, b: Point3| {
        cw_geom::Curve3D::Line(cw_geom::Line3D::create(a, b).expect("valid segment"))
    };
    let far = (Point3::new(10.0, 0.0, 0.0), Point3::new(20.0, 0.0, 0.0));
    let wire_edge = shell.wire_definition().wire_edge_definitions().add(
        def.create_vertex_definition(far.0),
        def.create_vertex_definition(far.1),
        segment(far.0, far.1),
    );
    assert_eq!(wire_edge.associative_id(), -1);
    let body = def.create_body().expect("the build succeeds");
    let edges = body.edges();
    assert_eq!(edges.len(), 5, "the loop's four, then the wire edge");
    let last = body.edge(edges[4]).expect("the wire edge");
    assert_eq!(body.vertex(last.start).expect("vertex").point, far.0);
    assert!(body.topology().edge_coedges(edges[4]).is_empty());

    // A shell with only a wire edge: a wire body.
    let def = BRepBodyDefinition::create();
    let shell = def.lump_definitions().add().shell_definitions().add();
    shell.wire_definition().wire_edge_definitions().add(
        def.create_vertex_definition(Point3::ORIGIN),
        def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0)),
        segment(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
    );
    let body = def.create_body().expect("the wire body builds");
    assert!(def.outcome_info().is_empty());
    assert!(body.faces().is_empty());
    assert_eq!(body.edges().len(), 1);
    assert_eq!(body.vertices().len(), 2);
}

/// `associativeID` defaults to −1 on edge, face and wire-edge definitions; any other
/// value — zero included — is reported as the entity id of the entries the entity
/// raises, and −1 as "unknown".
#[test]
fn associative_id_reports_every_value_but_minus_one() {
    use cw_brep::BRepBodyDefinition;

    let build_face_only = |tag: Option<i32>| {
        let def = BRepBodyDefinition::create();
        let face = def
            .lump_definitions()
            .add()
            .shell_definitions()
            .add()
            .face_definitions()
            .add(xy_plane(), false);
        if let Some(id) = tag {
            assert!(face.set_associative_id(id));
        }
        assert!(def.create_body().is_none());
        def.outcome_info()
    };
    {
        let def = BRepBodyDefinition::create();
        let v = def.create_vertex_definition(Point3::ORIGIN);
        let edge = def.create_edge_definition_by_curve(
            v.clone(),
            v.clone(),
            cw_geom::Curve3D::Line(
                cw_geom::Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                    .expect("valid segment"),
            ),
        );
        assert_eq!(edge.associative_id(), -1);
        let shell = def.lump_definitions().add().shell_definitions().add();
        assert_eq!(
            shell
                .face_definitions()
                .add(xy_plane(), false)
                .associative_id(),
            -1
        );
    }
    for (tag, id) in [
        (Some(133), "133"),
        (Some(0), "0"),
        (Some(-5), "-5"),
        (Some(-1), "unknown"),
        (None, "unknown"),
    ] {
        assert_eq!(
            build_face_only(tag),
            vec![
                r#"{"description":"body ID","entityID":"unknown","code":4}"#.to_string(),
                format!(r#"{{"description":"face has no loops","entityID":"{id}","code":33}}"#),
                r#"{"description":"face is unbounded","entityID":"unknown","code":46}"#.to_string(),
            ]
        );
    }
}

/// The extent is exact: the manager sphere spans [−1, 1]³, and a builder disk bounded
/// by a full circle with one seam vertex spans the whole circle, not the vertex.
#[test]
fn extent_is_exact() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Circle3D, Curve3D};
    use cw_math::BoundingBox3;

    let mgr = TemporaryBRepManager::get();
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    assert_eq!(
        sphere.bounding_box(),
        BoundingBox3::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0))
    );

    let def = BRepBodyDefinition::create();
    let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("circle");
    let seam = def.create_vertex_definition(Point3::ORIGIN + circle.reference_vector());
    let edge = def.create_edge_definition_by_curve(seam.clone(), seam, Curve3D::Circle(circle));
    def.lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add()
        .b_rep_co_edge_definitions()
        .add(edge, false);
    let body = def.create_body().expect("the disk builds");
    assert_eq!(body.vertices().len(), 1);
    let bb = body.bounding_box();
    assert!(bb.min.distance_to(Point3::new(-1.0, -1.0, 0.0)) < 1e-9);
    assert!(bb.max.distance_to(Point3::new(1.0, 1.0, 0.0)) < 1e-9);
}

/// An edge's curve need not end at its vertices: the vertices projected onto the curve
/// bound the edge, so a bottom edge whose curve stops halfway still spans the square.
/// An open single-edge loop fails only when its two vertices lie more than 0.05 cm
/// apart.
#[test]
fn edges_are_bounded_by_their_vertices() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D};
    use cw_math::eval::CurveEvaluator;

    let def = BRepBodyDefinition::create();
    let loop_def = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .face_definitions()
        .add(xy_plane(), false)
        .loop_definitions()
        .add();
    let short = def.create_edge_definition_by_curve(
        def.create_vertex_definition(Point3::ORIGIN),
        def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0)),
        Curve3D::Line(
            Line3D::create(Point3::ORIGIN, Point3::new(0.5, 0.0, 0.0)).expect("valid segment"),
        ),
    );
    loop_def.b_rep_co_edge_definitions().add(short, false);
    for (a, b) in [
        ((1.0, 0.0), (1.0, 1.0)),
        ((1.0, 1.0), (0.0, 1.0)),
        ((0.0, 1.0), (0.0, 0.0)),
    ] {
        loop_def
            .b_rep_co_edge_definitions()
            .add(straight_edge(&def, a, b), false);
    }
    let body = def.create_body().expect("the build succeeds");
    assert!(def.outcome_info().is_empty());
    let bottom = body.edge(body.edges()[0]).expect("the bottom edge");
    let r = bottom.curve.parameter_range();
    let len = bottom
        .curve
        .length_between(r.start, r.end)
        .expect("the length");
    assert!((len - 1.0).abs() < 1e-12);
    assert!((xy_face_area(&body, body.faces()[0]) - 1.0).abs() < 1e-12);

    let single_edge_loop = |gap: f64| {
        let def = BRepBodyDefinition::create();
        let loop_def = def
            .lump_definitions()
            .add()
            .shell_definitions()
            .add()
            .face_definitions()
            .add(xy_plane(), false)
            .loop_definitions()
            .add();
        let end = Point3::new(gap, 0.0, 0.0);
        let edge = def.create_edge_definition_by_curve(
            def.create_vertex_definition(Point3::ORIGIN),
            def.create_vertex_definition(end),
            Curve3D::Line(Line3D::create(Point3::ORIGIN, end).expect("valid segment")),
        );
        loop_def.b_rep_co_edge_definitions().add(edge, false);
        let _ = def.create_body();
        def.outcome_info()
    };
    assert_eq!(
        single_edge_loop(0.06),
        vec![
            r#"{"description":"body ID","entityID":"unknown","code":4}"#,
            r#"{"description":"error in face data","entityID":"unknown","code":13}"#,
            r#"{"description":"failed to import body","entityID":"unknown","code":40}"#,
        ]
    );
    assert!(
        single_edge_loop(0.04)
            .iter()
            .all(|entry| !entry.contains("\"code\":13"))
    );
}

/// Every setter stores what it is given: a curve setter takes any curve kind (an
/// infinite line too) and returns true, and no other field changes.
#[test]
fn setters_store_any_curve() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, InfiniteLine3D, Line3D};

    let def = BRepBodyDefinition::create();
    let v0 = def.create_vertex_definition(Point3::new(1.0, 2.0, 3.0));
    let v1 = def.create_vertex_definition(Point3::new(4.0, 5.0, 6.0));
    let good = Curve3D::Line(
        Line3D::create(Point3::new(1.0, 2.0, 3.0), Point3::new(4.0, 5.0, 6.0))
            .expect("valid segment"),
    );
    let edge = def.create_edge_definition_by_curve(v0.clone(), v1.clone(), good.clone());
    assert!(edge.set_associative_id(42));
    assert!(edge.set_is_mergeable(false));
    let infinite =
        Curve3D::InfiniteLine(InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).expect("line"));
    assert!(edge.set_model_space_curve(infinite.clone()));
    assert_eq!(edge.model_space_curve(), infinite);
    assert_eq!(edge.start_vertex().position(), v0.position());
    assert_eq!(edge.end_vertex().position(), v1.position());
    assert_eq!(edge.associative_id(), 42);
    assert!(!edge.is_mergeable());
    let wire_edge = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .wire_definition()
        .wire_edge_definitions()
        .add(v0.clone(), v1.clone(), good);
    assert!(wire_edge.set_model_space_curve(infinite.clone()));
    assert_eq!(wire_edge.model_space_curve(), infinite);
    assert!(v0.set_position(Point3::ORIGIN));
}

/// A coordinate system is a matrix: origin as the translation, the axes as the columns
/// exactly as given — no normalising, no perpendicularity check, zero and NaN accepted.
#[test]
fn coordinate_systems_live_in_the_matrix() {
    use cw_math::Matrix4;

    let mut m = Matrix4::IDENTITY;
    let axes = (
        Vector3::new(2.0, 0.0, 0.0),
        Vector3::new(0.0, 3.0, 0.0),
        Vector3::new(0.0, 0.0, 4.0),
    );
    m.set_with_coordinate_system(Point3::new(1.0, 2.0, 3.0), axes.0, axes.1, axes.2);
    assert_eq!(
        m.get_as_coordinate_system(),
        (Point3::new(1.0, 2.0, 3.0), axes.0, axes.1, axes.2)
    );
    m.set_with_coordinate_system(Point3::ORIGIN, Vector3::X, Vector3::ZERO, Vector3::Z);
    assert_eq!(m.get_as_coordinate_system().2, Vector3::ZERO);
    m.set_with_coordinate_system(
        Point3::new(f64::NAN, 0.0, 0.0),
        Vector3::X,
        Vector3::Y,
        Vector3::Z,
    );
    assert!(m.get_as_coordinate_system().0.x.is_nan());
}

/// Handle lifetime after manager operations: a face, edge or body handle stays
/// valid exactly as long as its entity exists. Copies, imprints and every create
/// method leave their inputs untouched; `transform` moves the body in place;
/// `deleteFaces` invalidates only the deleted faces, the survivors keeping their
/// handles; a boolean leaves the tool untouched.
#[test]
fn handle_lifetime() {
    use cw_brep::BRepEntity;
    use cw_math::Matrix4;

    let mgr = TemporaryBRepManager::get();
    let box_at = |center: Point3| {
        mgr.create_box(
            &OrientedBoundingBox3D::create(center, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
                .expect("valid oriented box"),
        )
        .expect("the box builds")
    };

    // copy: a new body; the input keeps every entity.
    let a = box_at(Point3::ORIGIN);
    let copied = mgr.copy(BRepEntity::Body(&a)).expect("the copy builds");
    assert_eq!(copied.faces().len(), 6);
    assert_eq!(a.faces().len(), 6);

    // transform: in place — the same object moves, nothing dangles.
    let mut t = box_at(Point3::ORIGIN);
    let shift = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 5.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    assert!(
        mgr.transform(Some(&mut t), Some(shift))
            .expect("the transform")
    );
    assert_eq!(t.faces().len(), 6);
    assert_eq!(t.bounding_box().min.x, 4.0);

    // deleteFaces: in place — the survivors resolve in the same body.
    let mut d = box_at(Point3::ORIGIN);
    let doomed = d.faces()[0];
    let x_face = d.faces()[5];
    assert!(mgr.delete_faces(&mut d, &[doomed]).expect("the deletion"));
    assert_eq!(d.faces().len(), 5);
    assert!(d.face(doomed).is_none());
    for id in d.edges() {
        assert!(d.edge(id).is_some());
    }
    // The +length face keeps its handle across the deletion.
    let cw_geom::Surface::Plane(plane) = &d.face(x_face).expect("the +X face survives").surface
    else {
        panic!("the box face is planar");
    };
    assert!(plane.unit_normal().is_equal_to(Vector3::X));
    assert!((plane.origin().x - 1.0).abs() < 1e-12);

    // booleanOperation (type 0, a difference): the target changes in place, the
    // tool is untouched.
    let mut target = box_at(Point3::ORIGIN);
    let tool = box_at(Point3::new(1.0, 1.0, 1.0));
    assert!(
        mgr.boolean_operation(Some(&mut target), Some(&tool), 0)
            .expect("the difference")
    );
    assert_eq!(tool.faces().len(), 6);

    // imprintOverlapBodies: both inputs keep every entity; the results are
    // new bodies whose edges all resolve.
    let x = box_at(Point3::ORIGIN);
    let y = box_at(Point3::new(1.0, 0.0, 0.0));
    let out = mgr
        .imprint_overlap_bodies(Some(&x), Some(&y), false, 0.0)
        .expect("the imprint");
    assert_eq!(x.faces().len(), 6);
    assert_eq!(y.faces().len(), 6);
    for id in out.body_one.edges() {
        assert!(out.body_one.edge(id).is_some());
    }
    for id in out.body_two.edges() {
        assert!(out.body_two.edge(id).is_some());
    }
}

/// No undo state: every manager call runs outside any document and leaves no
/// state behind, so the same call on equal inputs gives equal results.
#[test]
fn undo_labels() {
    let mgr = TemporaryBRepManager::get();
    let box_at = |center: Point3| {
        mgr.create_box(
            &OrientedBoundingBox3D::create(center, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
                .expect("valid oriented box"),
        )
        .expect("the box builds")
    };
    // Same inputs, same outputs: no hidden per-call state.
    let first = box_at(Point3::ORIGIN);
    let second = box_at(Point3::ORIGIN);
    assert_eq!(first, second);

    // imprint twice on the same inputs: identical arrays.
    let a = box_at(Point3::ORIGIN);
    let b = box_at(Point3::new(1.0, 0.0, 0.0));
    let o1 = mgr
        .imprint_overlap_bodies(Some(&a), Some(&b), true, 0.0)
        .expect("the first imprint");
    let o2 = mgr
        .imprint_overlap_bodies(Some(&a), Some(&b), true, 0.0)
        .expect("the second imprint");
    assert_eq!(o1.overlapping_faces_one, o2.overlapping_faces_one);
    assert_eq!(o1.overlapping_faces_two, o2.overlapping_faces_two);
    assert_eq!(o1.overlapping_edges_one, o2.overlapping_edges_one);
    assert_eq!(o1.overlapping_edges_two, o2.overlapping_edges_two);
}
