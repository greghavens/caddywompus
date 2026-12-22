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

/// Loop outer/inner classification (register item 1): the kernel converter
/// decides which loop of a face is outer and whether a loop runs reversed;
/// this crate keeps definition order and lets `cw-topology` treat the first
/// loop as outer. Here the hole loop is defined first: the crate keeps the
/// order (the first loop — the one `cw-topology` treats as outer — is the
/// hole) and the build succeeds without repair. Compare against Fusion: the
/// converter's outer-loop and loop-repair rules (§17 #29) on a face whose
/// hole loop is added first.
#[test]
#[ignore = "needs differential confirmation"]
fn hole_loop_added_first() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let def = BRepBodyDefinition::create();
    let edge = |a: (f64, f64), b: (f64, f64)| {
        let from = Point3::new(a.0, a.1, 0.0);
        let to = Point3::new(b.0, b.1, 0.0);
        def.create_edge_definition_by_curve(
            def.create_vertex_definition(from),
            def.create_vertex_definition(to),
            Curve3D::Line(Line3D::create(from, to).expect("valid segment")),
        )
        .expect("valid edge")
    };
    let lump = def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face = shell.face_definitions().add(
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane"),
        false,
    );
    // The hole loop is defined first; the outer loop second.
    let hole = face.loop_definitions().add();
    for (a, b) in [
        ((0.25, 0.25), (0.75, 0.25)),
        ((0.75, 0.25), (0.75, 0.75)),
        ((0.75, 0.75), (0.25, 0.75)),
        ((0.25, 0.75), (0.25, 0.25)),
    ] {
        hole.b_rep_co_edge_definitions().add(edge(a, b), false);
    }
    let outer = face.loop_definitions().add();
    for (a, b) in [
        ((0.0, 0.0), (1.0, 0.0)),
        ((1.0, 0.0), (1.0, 1.0)),
        ((1.0, 1.0), (0.0, 1.0)),
        ((0.0, 1.0), (0.0, 0.0)),
    ] {
        outer.b_rep_co_edge_definitions().add(edge(a, b), false);
    }

    let body = def.create_body().expect("the build succeeds");
    let face_id = body.faces()[0];
    let f = body.face(face_id).expect("the face resolves");
    assert_eq!(f.loops.len(), 2);
    // The crate's choice: definition order survives into the topology — the
    // first loop (outer per `cw-topology`) is the hole loop defined first.
    let first_loop = body.topology().loop_(f.loops[0]).expect("the first loop");
    let first_coedge = body
        .topology()
        .coedge(first_loop.coedges[0])
        .expect("the first co-edge");
    let first_edge = body.topology().edge(first_coedge.edge).expect("the edge");
    let first_point = body
        .topology()
        .vertex(first_edge.start)
        .expect("the vertex")
        .point;
    assert_eq!(
        first_point,
        Point3::new(0.25, 0.25, 0.0),
        "the hole loop defined first stays the first loop"
    );
}

/// `isMergeable` merging (register item 2): the flag is stored but no edge
/// merging happens in this reimplementation. Here one side of a square sheet
/// is split into two collinear edges, both `isMergeable` (the default true):
/// the built body keeps both edges. Compare against Fusion: whether the
/// converter merges collinear/seam mergeable edges (§7.2) — a fused body
/// would carry four edges, this one five.
#[test]
#[ignore = "needs differential confirmation"]
fn mergeable_edges_not_merged() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let def = BRepBodyDefinition::create();
    let edge = |a: (f64, f64), b: (f64, f64)| {
        let from = Point3::new(a.0, a.1, 0.0);
        let to = Point3::new(b.0, b.1, 0.0);
        def.create_edge_definition_by_curve(
            def.create_vertex_definition(from),
            def.create_vertex_definition(to),
            Curve3D::Line(Line3D::create(from, to).expect("valid segment")),
        )
        .expect("valid edge")
    };
    let lump = def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face = shell.face_definitions().add(
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane"),
        false,
    );
    let loop_def = face.loop_definitions().add();
    // The bottom edge split at x = 0.5: two collinear mergeable edges.
    let e1 = edge((0.0, 0.0), (0.5, 0.0));
    let e2 = edge((0.5, 0.0), (1.0, 0.0));
    assert!(e1.is_mergeable() && e2.is_mergeable());
    loop_def.b_rep_co_edge_definitions().add(e1, false);
    loop_def.b_rep_co_edge_definitions().add(e2, false);
    loop_def
        .b_rep_co_edge_definitions()
        .add(edge((1.0, 0.0), (1.0, 1.0)), false);
    loop_def
        .b_rep_co_edge_definitions()
        .add(edge((1.0, 1.0), (0.0, 1.0)), false);
    loop_def
        .b_rep_co_edge_definitions()
        .add(edge((0.0, 1.0), (0.0, 0.0)), false);

    let body = def.create_body().expect("the build succeeds");
    assert_eq!(body.faces().len(), 1);
    assert_eq!(
        body.edges().len(),
        5,
        "the crate merges nothing: both collinear edges survive"
    );
}

/// `doFullHealing` (register item 3): the setting is stored but never passed
/// to the converter, so it cannot change the build. Here the recorded
/// edge-inconsistency definition — one healing would repair — is built with
/// the flag both ways: identical outcome entries, no body either way.
/// Compare against Fusion: a definition healing would repair, with the flag
/// both ways (§7.2).
#[test]
#[ignore = "needs differential confirmation"]
fn full_healing_no_effect() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let def = BRepBodyDefinition::create();
    assert!(def.do_full_healing(), "the default is true");
    let lump = def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face = shell.face_definitions().add(
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane"),
        false,
    );
    let loop_def = face.loop_definitions().add();
    // The recorded inconsistent edge: vertices at X 0 and 2, curve ends at
    // X 0 and 1 — the mismatch healing would repair.
    let v0 = def.create_vertex_definition(Point3::ORIGIN);
    let v2 = def.create_vertex_definition(Point3::new(2.0, 0.0, 0.0));
    let bad_edge = def
        .create_edge_definition_by_curve(
            v0,
            v2,
            Curve3D::Line(
                Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)).expect("valid segment"),
            ),
        )
        .expect("the mismatched edge is accepted at creation");
    loop_def.b_rep_co_edge_definitions().add(bad_edge, false);

    assert!(def.set_do_full_healing(true));
    assert!(def.create_body().is_none());
    let with_healing = def.outcome_info();
    assert!(def.set_do_full_healing(false));
    assert!(def.create_body().is_none());
    assert_eq!(
        def.outcome_info(),
        with_healing,
        "the flag changes nothing: the entries are identical"
    );
}

/// Wire definitions (register item 4): a shell's wire definition does not
/// influence the built topology in this crate. Here the shell carries a wire
/// definition with an edge far from the face's loops: the built body follows
/// the loops, not the wire. Compare against Fusion: a shell whose wire
/// differs from its loops (§7.1: exactly one wire per shell, contents
/// unread).
#[test]
#[ignore = "needs differential confirmation"]
fn wire_definition_unused() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let def = BRepBodyDefinition::create();
    let edge = |a: (f64, f64), b: (f64, f64)| {
        let from = Point3::new(a.0, a.1, 0.0);
        let to = Point3::new(b.0, b.1, 0.0);
        def.create_edge_definition_by_curve(
            def.create_vertex_definition(from),
            def.create_vertex_definition(to),
            Curve3D::Line(Line3D::create(from, to).expect("valid segment")),
        )
        .expect("valid edge")
    };
    let lump = def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face = shell.face_definitions().add(
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane"),
        false,
    );
    let loop_def = face.loop_definitions().add();
    for (a, b) in [
        ((0.0, 0.0), (1.0, 0.0)),
        ((1.0, 0.0), (1.0, 1.0)),
        ((1.0, 1.0), (0.0, 1.0)),
        ((0.0, 1.0), (0.0, 0.0)),
    ] {
        loop_def.b_rep_co_edge_definitions().add(edge(a, b), false);
    }
    // A wire definition whose edge sits far from the loops.
    let wire_edge = shell
        .wire_definition()
        .wire_edge_definitions()
        .add(
            def.create_vertex_definition(Point3::new(10.0, 0.0, 0.0)),
            def.create_vertex_definition(Point3::new(20.0, 0.0, 0.0)),
            Curve3D::Line(
                Line3D::create(Point3::new(10.0, 0.0, 0.0), Point3::new(20.0, 0.0, 0.0))
                    .expect("valid segment"),
            ),
        )
        .expect("valid wire edge");
    assert_eq!(wire_edge.associative_id(), -1);

    let body = def.create_body().expect("the build succeeds");
    assert_eq!(body.edges().len(), 4, "the loops' edges, not the wire's");
    for id in body.vertices() {
        let p = body.topology().vertex(id).expect("the vertex").point;
        assert!(
            (p.x - 10.0).abs() > 1.0,
            "the wire's geometry does not reach the body: {p:?}"
        );
    }
}

/// `associativeID` (register item 5): the −1 default means "never set" and
/// the converter tags faces/edges whose data-extension id is present; this
/// layer stores the id and has no entity-tagging channel. Pinned: every
/// definition defaults to −1, and a tagged entity carries the decimal id in
/// `outcomeInfo` while an untagged one carries "unknown". Compare against
/// Fusion: tagged vs untagged entities after `createBody` (§17 #53).
#[test]
#[ignore = "needs differential confirmation"]
fn associative_id_default_negative() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let build_face_only = |tag: Option<i32>| {
        let def = BRepBodyDefinition::create();
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let face = shell.face_definitions().add(
            Plane::create(Point3::ORIGIN, Vector3::Z)
                .map(Surface::Plane)
                .expect("valid plane"),
            false,
        );
        if let Some(id) = tag {
            assert!(face.set_associative_id(id));
        }
        assert!(def.create_body().is_none());
        def.outcome_info()
    };
    // Defaults: −1 ("never set") on the edge, face and wire-edge definitions.
    {
        let def = BRepBodyDefinition::create();
        let v = def.create_vertex_definition(Point3::ORIGIN);
        let edge = def
            .create_edge_definition_by_curve(
                v.clone(),
                v.clone(),
                Curve3D::Line(
                    Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                        .expect("valid segment"),
                ),
            )
            .expect("valid edge");
        assert_eq!(edge.associative_id(), -1);
        let shell = def.lump_definitions().add().shell_definitions().add();
        let face = shell.face_definitions().add(
            Plane::create(Point3::ORIGIN, Vector3::Z)
                .map(Surface::Plane)
                .expect("valid plane"),
            false,
        );
        assert_eq!(face.associative_id(), -1);
    }
    // The tagged entity carries the decimal id; the untagged, "unknown".
    assert_eq!(
        build_face_only(Some(133)),
        vec![
            r#"{"description":"body ID","entityID":"unknown","code":4}"#,
            r#"{"description":"face has no loops","entityID":"133","code":33}"#,
            r#"{"description":"face is unbounded","entityID":"unknown","code":46}"#,
        ]
    );
    assert_eq!(
        build_face_only(None),
        vec![
            r#"{"description":"body ID","entityID":"unknown","code":4}"#,
            r#"{"description":"face has no loops","entityID":"unknown","code":33}"#,
            r#"{"description":"face is unbounded","entityID":"unknown","code":46}"#,
        ]
    );
}

/// Extent sampling (register item 6): the body extent is sampled from the
/// vertices only — curved geometry is not sampled — while the kernel's
/// `getEntityBox` is exact. Pinned: a manager primitive carries its exact
/// extent, but a builder-built body's extent is the vertices' bounding box
/// even when the face's surface is curved. Here a sphere face built through
/// the builder with one seam vertex has the degenerate vertex box as its
/// extent, not the sphere's true [−1, 1]³. Compare against Fusion: a
/// sphere/cylinder body's bounding box (§8: `getEntityBox` exact in the
/// kernel).
#[test]
#[ignore = "needs differential confirmation"]
fn extent_samples_vertices_only() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Circle3D, Curve3D, Sphere, Surface};
    use cw_math::BoundingBox3;
    use cw_math::eval::CurveEvaluator;

    // The manager primitive: the exact extent.
    let mgr = TemporaryBRepManager::get();
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    assert_eq!(
        sphere.bounding_box(),
        BoundingBox3::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0)),
        "the manager primitive's extent is exact"
    );

    // The builder: the extent is the vertices' box, curved surface or not.
    let def = BRepBodyDefinition::create();
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("valid circle"),
    );
    // Place the seam vertex exactly at the curve's start (whatever the
    // reference direction is) so the edge passes the consistency check. One
    // vertex handle for both ends — the closed-curve rule (§7.2).
    let seam = circle
        .evaluate(circle.parameter_range().start, 0)
        .expect("the circle evaluates")
        .point;
    let seam_vertex = def.create_vertex_definition(seam);
    let edge = def
        .create_edge_definition_by_curve(seam_vertex.clone(), seam_vertex, circle)
        .expect("valid closed edge");
    let lump = def.lump_definitions().add();
    let shell = lump.shell_definitions().add();
    let face = shell.face_definitions().add(
        Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).expect("valid sphere")),
        false,
    );
    let loop_def = face.loop_definitions().add();
    loop_def.b_rep_co_edge_definitions().add(edge, false);
    let body = def.create_body().expect("the sphere face builds");
    assert_eq!(body.vertices().len(), 1);
    assert_eq!(
        body.bounding_box(),
        BoundingBox3::from_points(&[seam]).expect("the vertex box"),
        "the extent is the vertices' box"
    );
    assert_ne!(
        body.bounding_box(),
        BoundingBox3::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0)),
        "curved geometry is not sampled"
    );
}

/// Edge-consistency tolerance (register item 7): `create_body`'s import phase
/// compares an edge's curve ends with its vertex positions under the point
/// tolerance (`POINT_EQUALITY_TOL` = 1e-10); the converter's own epsilon is
/// not settled. Pinned at the boundary: an end 5e-11 away (inside the
/// tolerance) builds; one 5e-9 away (outside) fails with the recorded code
/// 13 + 40 sequence. Compare against Fusion: near-miss vertex/curve pairs
/// (§16.1a stage 5 fixes the code sequence, not the epsilon).
#[test]
#[ignore = "needs differential confirmation"]
fn edge_consistency_epsilon() {
    use cw_brep::{BRepBodyDefinition, POINT_EQUALITY_TOL};
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::Vector3;

    let build_with_offset = |offset: f64| {
        let def = BRepBodyDefinition::create();
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let face = shell.face_definitions().add(
            Plane::create(Point3::ORIGIN, Vector3::Z)
                .map(Surface::Plane)
                .expect("valid plane"),
            false,
        );
        let loop_def = face.loop_definitions().add();
        let v0 = def.create_vertex_definition(Point3::ORIGIN);
        let v1 = def.create_vertex_definition(Point3::new(1.0 + offset, 0.0, 0.0));
        let edge = def
            .create_edge_definition_by_curve(
                v0,
                v1,
                Curve3D::Line(
                    Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                        .expect("valid segment"),
                ),
            )
            .expect("the mismatched edge is accepted at creation");
        loop_def.b_rep_co_edge_definitions().add(edge, false);
        (def.create_body(), def.outcome_info())
    };

    // Pin the tolerance value itself; the builds below bracket it.
    let tol = POINT_EQUALITY_TOL;
    assert!(tol > 5e-11 && tol < 5e-9, "the tolerance is 1e-10: {tol}");
    // Inside the tolerance: consistent, the body builds.
    let (body, info) = build_with_offset(5e-11);
    assert!(body.is_some(), "5e-11 is within 1e-10: {info:?}");
    assert!(info.is_empty());
    // Outside: inconsistent — the recorded code 13 + 40 sequence, no body.
    let (body, info) = build_with_offset(5e-9);
    assert!(body.is_none());
    assert_eq!(
        info,
        vec![
            r#"{"description":"body ID","entityID":"unknown","code":4}"#,
            r#"{"description":"error in face data","entityID":"unknown","code":13}"#,
            r#"{"description":"failed to import body","entityID":"unknown","code":40}"#,
        ]
    );
}

/// Partial state after a failed `set` (register item 8): the crate's setters
/// validate first and leave the object unchanged on failure. Pinned by
/// reading back every field after the one failing setter family (the curve
/// setters reject a non-valid curve kind): the failed set returns false and
/// every field — curve, vertices, mergeable flag, associative id — is
/// unchanged. Compare against Fusion: the recorded probes do not read back
/// after a failed set.
#[test]
#[ignore = "needs differential confirmation"]
fn failed_set_leaves_no_partial_state() {
    use cw_brep::BRepBodyDefinition;
    use cw_geom::{Curve3D, InfiniteLine3D, Line3D};
    use cw_math::Vector3;

    let def = BRepBodyDefinition::create();
    let v0 = def.create_vertex_definition(Point3::new(1.0, 2.0, 3.0));
    let v1 = def.create_vertex_definition(Point3::new(4.0, 5.0, 6.0));
    let good = Curve3D::Line(
        Line3D::create(Point3::new(1.0, 2.0, 3.0), Point3::new(4.0, 5.0, 6.0))
            .expect("valid segment"),
    );
    let edge = def
        .create_edge_definition_by_curve(v0.clone(), v1.clone(), good.clone())
        .expect("valid edge");
    edge.set_associative_id(42);
    edge.set_is_mergeable(false);
    let bad = Curve3D::InfiniteLine(
        InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).expect("valid line"),
    );

    // The failed set returns false ...
    assert!(!edge.set_model_space_curve(bad.clone()));
    // ... and leaves every field unchanged (read back after the failure).
    assert_eq!(edge.model_space_curve(), good);
    assert_eq!(edge.start_vertex().position(), v0.position());
    assert_eq!(edge.end_vertex().position(), v1.position());
    assert_eq!(edge.associative_id(), 42);
    assert!(!edge.is_mergeable());
    // The same rule on the wire-edge setter family.
    let wire_edge = def
        .lump_definitions()
        .add()
        .shell_definitions()
        .add()
        .wire_definition()
        .wire_edge_definitions()
        .add(v0.clone(), v1.clone(), good.clone())
        .expect("valid wire edge");
    assert!(!wire_edge.set_model_space_curve(bad));
    assert_eq!(wire_edge.model_space_curve(), good);
    // The other setters never fail (§7.2): they store unconditionally.
    assert!(edge.set_is_mergeable(true));
    assert!(edge.set_associative_id(7));
    assert!(v0.set_position(Point3::ORIGIN));
}

/// `CoordinateSystem3D` provisional member set (register item 9): the
/// construction feature map describes no `CoordinateSystem3D` member set, so
/// the crate stores origin + three axes as a 4×4 placement. Pinned: axes are
/// stored normalised, non-perpendicular axes are accepted, a zero-length or
/// non-finite axis fails with code 3, and origin/axes round-trip. Compare
/// against Fusion: the type's member set and normalisation.
#[test]
#[ignore = "needs differential confirmation"]
fn coordinate_system_provisional_member_set() {
    use cw_brep::{CoordinateSystem3D, GenericErrorCode};

    // Axes stored normalised; origin round-trips.
    let cs = CoordinateSystem3D::create(
        Point3::new(1.0, 2.0, 3.0),
        Vector3::new(2.0, 0.0, 0.0),
        Vector3::new(0.0, 3.0, 0.0),
        Vector3::new(0.0, 0.0, 4.0),
    )
    .expect("the system builds");
    assert_eq!(cs.origin(), Point3::new(1.0, 2.0, 3.0));
    assert_eq!(cs.x_axis(), Vector3::X);
    assert_eq!(cs.y_axis(), Vector3::Y);
    assert_eq!(cs.z_axis(), Vector3::Z);
    assert_eq!(cs.copy(), cs);

    // Non-perpendicular axes accepted, stored normalised as given.
    let tilted = CoordinateSystem3D::create(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::Z,
    )
    .expect("non-perpendicular axes are accepted");
    assert_eq!(tilted.y_axis(), Vector3::new(1.0, 1.0, 0.0).normalized());

    // Zero-length and non-finite axes fail with code 3; so does a non-finite
    // origin.
    let err = CoordinateSystem3D::create(Point3::ORIGIN, Vector3::X, Vector3::ZERO, Vector3::Z)
        .expect_err("the zero-length axis fails");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `y_axis`");
    let err = CoordinateSystem3D::create(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(f64::NAN, 0.0, 0.0),
        Vector3::Z,
    )
    .expect_err("the non-finite axis fails");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    let err = CoordinateSystem3D::create(
        Point3::new(f64::NAN, 0.0, 0.0),
        Vector3::X,
        Vector3::Y,
        Vector3::Z,
    )
    .expect_err("the non-finite origin fails");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `origin`");
}

/// Handle lifetime after manager operations (register item 16): which
/// temporary-body operations invalidate existing handles, and collection
/// order after reopen, are open (§17 #21, #52); the recorded probe is that
/// disjoint intersection invalidates both handles. The crate's temporary
/// bodies are owned values with no handle channel: every operation leaves
/// the caller's objects in a defined state, pinned here per operation
/// family. Compare against Fusion: handle reads after each operation.
#[test]
#[ignore = "needs differential confirmation"]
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
    assert!(mgr.delete_faces(&mut d, &[doomed]).expect("the deletion"));
    assert_eq!(d.faces().len(), 5);
    for id in d.edges() {
        assert!(d.edge(id).is_some());
    }

    // booleanOperation: the target moves in place, the tool is untouched.
    // The offset shares no face plane with the target (coplanar overlaps are
    // the M1 engine's registered refusal, item 26).
    let mut target = box_at(Point3::ORIGIN);
    let tool = box_at(Point3::new(1.0, 1.0, 1.0));
    assert!(
        mgr.boolean_operation(Some(&mut target), Some(&tool), 0)
            .expect("the union")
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

/// Undo-label counts (register item 20): whether each manager call would
/// emit one undo label is open (§17 #34, #64); the label table (§15.3)
/// belongs to the document layer and this crate has no transaction channel.
/// Pinned: manager operations are deterministic functions of their inputs —
/// the same call on equal inputs gives equal results, and no document or
/// undo state exists between calls to observe. Compare against Fusion: the
/// undo history around each operation.
#[test]
#[ignore = "needs differential confirmation"]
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
