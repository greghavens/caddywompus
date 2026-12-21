//! Differential pins: one test per `UNCERTAIN.md` item, stating the crate's current
//! choice where the decompiled bodies leave a behaviour open and what to compare
//! against Fusion. Marked `#[ignore = "needs differential confirmation"]` so the
//! default suite does not depend on unconfirmed behaviour;
//! `cargo test -p cw-brep -- --ignored` runs them.

use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

/// Zero-height `createBox` (§8): only "zero height returns a body of zero volume" is
/// recorded; the crate collapses the box to its mid-plane rectangle — one planar face
/// (normal +height), four edges, four vertices, one open shell. Compare against
/// Fusion: the entity counts and the topology of the zero-height body.
#[test]
#[ignore = "needs differential confirmation"]
fn create_box_zero_height_returns_a_zero_volume_sheet() {
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 4.0, 0.0)
        .expect("valid oriented box");
    let body = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("zero height returns a body");
    assert_eq!(body.faces().len(), 1);
    assert_eq!(body.edges().len(), 4);
    assert_eq!(body.vertices().len(), 4);
}

/// Sub-tolerance `createBox` dimension (§8): the recorded row covers only a zero length
/// or width; a positive dimension below the global point tolerance is unrecorded. The
/// crate rejects it through the edge-validity rule (coincident ends under the tolerance)
/// with the geometry rejection, code 3. Compare against Fusion: a 1e−15 dimension with
/// the other dimensions at 2 — a degenerate solid, a validation failure, or an error.
#[test]
#[ignore = "needs differential confirmation"]
fn create_box_sub_tolerance_dimension() {
    let obb =
        OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 1e-15, 2.0, 6.0)
            .expect("the oriented box accepts 1e−15");
    let err = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect_err("the crate rejects the sub-tolerance edge");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// Pointed-cone apex topology (register item 21): §8 records only that (1, 0) produces a
/// pointed cone (volume π). The crate follows the degenerate-edge example (the apex
/// "edge" of a cone): a pole edge at the second point with one co-edge in its own loop
/// of the side face — two faces (side, base), the base circle plus the pole. Compare
/// against Fusion: the pointed cone's entity counts and the apex representation (a
/// pole edge, a vertex, or no apex entity at all).
#[test]
#[ignore = "needs differential confirmation"]
fn create_cylinder_or_cone_pointed_cone_apex_pole() {
    let body = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 3.0), 0.0)
        .expect("the pointed cone builds")
        .expect("distinct points give a body");
    assert_eq!(body.faces().len(), 2);
    assert_eq!(body.edges().len(), 2);
    assert_eq!(body.vertices().len(), 2);
    let poles = body
        .edges()
        .iter()
        .filter(|e| body.edge(**e).is_some_and(|e| e.is_degenerate()))
        .count();
    assert_eq!(poles, 1, "the crate represents the apex as a pole edge");
    let side = body.face(body.faces()[0]).expect("the face resolves");
    assert_eq!(side.loops.len(), 2, "base loop plus the apex loop");
}

/// Coincident-points null boundary (register item 22): §8 records "Coincident points:
/// null" for `createCylinderOrCone`. The crate treats the null case as exact coordinate
/// equality; a positive separation below the global point tolerance does not build —
/// the axis normalization keeps the sub-tolerance vector unnormalized and the geometry
/// factories reject the non-unit normal (code 3), matching the sub-tolerance `createBox`
/// rejection. Compare against Fusion: points 1e−15 apart — a solid or null.
#[test]
#[ignore = "needs differential confirmation"]
fn create_cylinder_or_cone_sub_tolerance_separation() {
    let err = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 1e-15), 1.0)
        .expect_err("the crate rejects the sub-tolerance separation");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// Elliptical major-axis projection (register item 12): §8 says `majorAxisDirection`
/// "should be perpendicular to the axis" without recording whether a tilted direction is
/// projected or rejected. The crate passes the direction through unchanged; the geometry
/// factories check it against the axis under the global tolerance and reject (code 3).
/// Compare against Fusion: a tilted direction on `createEllipticalCylinderOrCone` — a
/// built solid (projected) or a rejection.
#[test]
#[ignore = "needs differential confirmation"]
fn elliptical_axis_projection() {
    let err = TemporaryBRepManager::get()
        .create_elliptical_cylinder_or_cone(
            Point3::ORIGIN,
            2.0,
            1.0,
            Point3::new(0.0, 0.0, 2.0),
            2.0,
            Vector3::new(1.0, 0.0, 1.0),
        )
        .expect_err("the crate rejects the tilted direction");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// Elliptical radius edge cases (register item 23): §8 lists no radius rules for
/// `createEllipticalCylinderOrCone` and no pointed variant. The crate builds the end
/// ellipses first, so every invalid radius raises code 3 from the ellipse factory; a
/// second major radius of 0 fails instead of tapering to a point. Compare against
/// Fusion: the same radius edge cases and the pointed case.
#[test]
#[ignore = "needs differential confirmation"]
fn elliptical_unrecorded_radius_cases() {
    let mgr = TemporaryBRepManager::get();
    // major2 = 0: no pointed elliptical cone.
    let err = mgr
        .create_elliptical_cylinder_or_cone(
            Point3::ORIGIN,
            2.0,
            1.0,
            Point3::new(0.0, 0.0, 2.0),
            0.0,
            Vector3::X,
        )
        .expect_err("the crate rejects major2 = 0");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
    // minor > major fails the ellipse factory.
    let err = mgr
        .create_elliptical_cylinder_or_cone(
            Point3::ORIGIN,
            1.0,
            2.0,
            Point3::new(0.0, 0.0, 2.0),
            1.0,
            Vector3::X,
        )
        .expect_err("the crate rejects minor > major");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
    // Coincident points leave a tolerance-zero axis (code 3).
    let err = mgr
        .create_elliptical_cylinder_or_cone(
            Point3::ORIGIN,
            2.0,
            1.0,
            Point3::ORIGIN,
            2.0,
            Vector3::X,
        )
        .expect_err("the crate rejects coincident points");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// Wire self-intersection semantics (register item 24): §8 records that
/// `createWireFromCurves` fails self-intersecting input when the flag is false,
/// but not what counts as a self-intersection or which error is raised. The
/// crate treats a shared endpoint as a legitimate junction (chains succeed),
/// every other contact — including a positive-length collinear overlap — as an
/// intersection, raised as code 3. Compare against Fusion: T-junctions,
/// endpoint-sharing chains, overlaps, and tangencies.
#[test]
#[ignore = "needs differential confirmation"]
fn wire_self_intersection_semantics() {
    use cw_geom::{Curve3D, Line3D};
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
    // A chain sharing an endpoint is a junction, not a self-intersection.
    let chain = [
        line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        line((1.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
    ];
    mgr.create_wire_from_curves(&chain, false)
        .expect("the crate accepts the endpoint-sharing chain");
    // A T-junction — contact at one curve's endpoint, the other's middle — is a
    // self-intersection.
    let t_junction = [
        line((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
        line((1.0, -1.0, 0.0), (1.0, 0.0, 0.0)),
    ];
    let err = mgr
        .create_wire_from_curves(&t_junction, false)
        .expect_err("the crate rejects the T-junction");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
    // A positive-length collinear overlap is an intersection.
    let overlap = [
        line((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)),
        line((1.0, 0.0, 0.0), (3.0, 0.0, 0.0)),
    ];
    let err = mgr
        .create_wire_from_curves(&overlap, false)
        .expect_err("the crate rejects the overlap");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// Helix open conventions (register item 15): §8 records the quarter-turn
/// endpoint and the pitch-0 / turns-0 / turns-−1 rejections, but not the edge
/// representation, the taper sign, negative pitch, the taper-reaches-the-axis
/// turn or the on-axis start. The crate builds the edge as a degree-1 NURBS
/// through a polyline approximation (256 samples per turn; ends exact,
/// interior chordal), tapers by tan(taper_angle) per unit of axial rise,
/// allows a negative pitch, and lets the radius continue linearly through
/// zero. Compare against Fusion: edge curve type and sampling, taper fixtures,
/// negative pitch, on-axis start.
#[test]
#[ignore = "needs differential confirmation"]
fn helix_taper_limits() {
    use cw_brep::points_equal;
    use cw_geom::Curve3D;
    use cw_math::eval::CurveEvaluator;
    let mgr = TemporaryBRepManager::get();
    let start = Point3::new(1.0, 0.0, 0.0);
    let end_point_of = |body: &cw_brep::BRepBody| -> Point3 {
        let edge = body.edge(body.edges()[0]).expect("the edge resolves");
        let range = edge.curve.parameter_range();
        edge.curve
            .evaluate(range.end, 0)
            .expect("the curve evaluates")
            .point
    };

    // Representation: one Nurbs edge. Halfway between two samples the curve
    // is chordal — within the sampling error of the exact helix.
    let body = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, start, 1.0, 0.25, 0.0)
        .expect("the helix builds");
    let edge = body.edge(body.edges()[0]).expect("the edge resolves");
    assert!(matches!(edge.curve, Curve3D::Nurbs(_)));
    let range = edge.curve.parameter_range();
    // The parameter is the knot index: s spans map to the angle
    // (0.25·2π)·s/(range end), and the rise is the angle over 2π.
    let s = (range.start + range.end) / 2.0 + 0.5;
    let p = edge.curve.evaluate(s, 0).expect("evaluates").point;
    let angle = 0.25 * std::f64::consts::TAU * s / (range.end - range.start);
    let exact = Point3::new(angle.cos(), angle.sin(), angle / std::f64::consts::TAU);
    let dev = (p - exact).length();
    // The chordal deviation at half a span is r·(1−cos(Δθ/2)) ≈ 7.5e-5; the
    // pin only needs the interior to stay within a loose bound of the helix.
    assert!(dev < 1e-3, "interior deviates {dev} from the exact helix");

    // Negative pitch: the helix descends; the crate allows it.
    let body = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, start, -1.0, 0.25, 0.0)
        .expect("the crate allows a negative pitch");
    assert!(points_equal(
        end_point_of(&body),
        Point3::new(0.0, 1.0, -0.25)
    ));

    // Taper sign: a positive taper narrows as the helix rises — here the
    // radius reaches zero exactly at the end of one full turn (pitch 1,
    // taper π/4), so the far end sits on the axis.
    let body = mgr
        .create_helix_wire(
            Point3::ORIGIN,
            Vector3::Z,
            start,
            1.0,
            1.0,
            std::f64::consts::FRAC_PI_4,
        )
        .expect("the taper-reaching-the-axis turn builds");
    let end = end_point_of(&body);
    assert!(points_equal(end, Point3::new(0.0, 0.0, 1.0)));

    // Past the axis: the radius continues linearly through zero (taper atan 2
    // over one full turn leaves radius −1, so the far end mirrors past the
    // axis to (−1, 0, 1)).
    let body = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, start, 1.0, 1.0, 2.0f64.atan())
        .expect("the radius past the axis builds");
    assert!(points_equal(
        end_point_of(&body),
        Point3::new(-1.0, 0.0, 1.0)
    ));

    // On-axis start: the angle reference direction is arbitrary; the crate
    // still builds (a zero-radius helix is a segment along the axis).
    let body = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, Point3::ORIGIN, 1.0, 0.25, 0.0)
        .expect("the on-axis start builds");
    assert!(points_equal(
        end_point_of(&body),
        Point3::new(0.0, 0.0, 0.25)
    ));

    // Non-finite inputs raise 3 (the parameter names are the crate's mapping).
    let err = mgr
        .create_helix_wire(Point3::ORIGIN, Vector3::Z, start, f64::NAN, 0.25, 0.0)
        .expect_err("a non-finite pitch fails");
    assert_eq!(
        err.code(),
        cw_brep::error::GenericErrorCode::BadApiCallError
    );
}

/// `planeIntersection` disk sizing (UNCERTAIN.md item 10): Fusion's section is
/// inferred to be made by a planar disk sized from the body's bounding box
/// (`getEntityBox` + `sheetFromFaces`). The crate instead intersects each face
/// directly with the infinite plane: a planar face is cut along the plane-plane
/// line (its loop edges' crossings, projected onto the line, sorted,
/// deduplicated and paired into consecutive segments), a non-planar face keeps
/// the geometry library's surface-intersection curves. The result is a wire
/// body — free edges only, no faces, no disk. Open: the disk sizing rule,
/// tangent contact, and the order/orientation of the section edges. The crate's
/// order is the body's face order, segments within a face in section-line
/// parameter order. Compare: section curves of a sphere/cylinder by an offset
/// plane.
#[test]
#[ignore = "needs differential confirmation"]
fn plane_intersection_disk_sizing() {
    use cw_geom::{Curve3D, Plane};
    let mgr = TemporaryBRepManager::get();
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
    let plane = Plane::create(Point3::new(0.5, 0.0, 0.0), Vector3::X).expect("valid plane");
    let section = mgr
        .plane_intersection(&box_body, &plane)
        .expect("the section builds");
    // The crate's choice: free edges only, no faces, no disk.
    assert_eq!(section.edges().len(), 4);
    assert!(section.faces().is_empty());
    // The crate's order: the body's face order; within a face, segments in
    // section-line parameter order. Every section edge here is a line.
    for id in section.edges() {
        let edge = section.edge(id).expect("the edge resolves");
        assert!(matches!(edge.curve, Curve3D::Line(_)));
    }
    // A non-planar face keeps the geometry library's curve untrimmed: the
    // sphere sectioned at z = 0.5 is one closed circle.
    let sphere = mgr
        .create_sphere(Point3::ORIGIN, 1.0)
        .expect("the sphere builds");
    let plane = Plane::create(Point3::new(0.0, 0.0, 0.5), Vector3::Z).expect("valid plane");
    let section = mgr
        .plane_intersection(&sphere, &plane)
        .expect("the section builds");
    assert_eq!(section.edges().len(), 1);
    assert!(section.faces().is_empty());
}

/// `createFaceFromPlanarWires` (UNCERTAIN item 25): the crate's current choice
/// for the unrecorded inputs — empty input gives the empty body, a wire that
/// is not a single closed loop, wires that are not coplanar, and a wire that
/// crosses itself all raise 3 (`wireBodies`). Compare against Fusion for the
/// same inputs.
#[test]
#[ignore = "needs differential confirmation"]
fn face_from_planar_wires_open_conventions() {
    use cw_brep::error::GenericErrorCode;
    use cw_geom::{Circle3D, Curve3D, Line3D};
    let mgr = TemporaryBRepManager::get();
    let line = |from: Point3, to: Point3| -> Curve3D {
        Curve3D::Line(Line3D::create(from, to).expect("a valid segment"))
    };

    // Empty input: the empty body (unrecorded).
    let empty = mgr
        .create_face_from_planar_wires(&[])
        .expect("the empty input gives the empty body");
    assert!(empty.faces().is_empty() && empty.edges().is_empty());

    // An open chain (two segments sharing an endpoint, degree-one ends):
    // rejected as a non-closed wire.
    let chain = mgr
        .create_wire_from_curves(
            &[
                line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
                line(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)),
            ],
            false,
        )
        .expect("the open chain builds as a wire");
    let err = mgr
        .create_face_from_planar_wires(&[chain.0])
        .expect_err("the open chain is not a closed wire");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `wireBodies`");

    // Non-coplanar wires: a circle in the XY plane and a circle in the XZ
    // plane. Rejected by the coplanarity check.
    let flat = mgr
        .create_wire_from_curves(
            &[Curve3D::Circle(
                Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0)
                    .expect("a valid circle"),
            )],
            false,
        )
        .expect("the flat circle wire builds");
    let tilted = mgr
        .create_wire_from_curves(
            &[Curve3D::Circle(
                Circle3D::create_by_center(Point3::new(5.0, 0.0, 0.0), Vector3::Y, 1.0)
                    .expect("a valid circle"),
            )],
            false,
        )
        .expect("the tilted circle wire builds");
    let err = mgr
        .create_face_from_planar_wires(&[flat.0, tilted.0])
        .expect_err("the wires are not coplanar");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `wireBodies`");

    // A closed wire that crosses itself (the bowtie (0,0)-(2,0)-(0,2)-(2,2)-
    // (0,0), crossing at (1,1)): rejected.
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
        .expect("the self-crossing loop builds with self-intersections allowed");
    let err = mgr
        .create_face_from_planar_wires(&[bowtie.0])
        .expect_err("the self-crossing wire is rejected");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "a validation failure for `wireBodies`");
}

/// Silhouette kernel tolerance and order (§8 `createSilhouetteCurves`, item 11):
/// the kernel silhouette routine (`ASMINTR232`) decides the curve set and the
/// order; the API checks and the two-stage zero-direction behaviour are settled.
/// The crate's current choices, pinned here: a cylindrical face viewed across
/// its axis gives exactly two lines at ±the radial direction at right angles to
/// the view (`a × v⊥` first, then its opposite), trimmed to the face's axial
/// range; the sign of the view direction does not matter; cone and torus faces
/// give no curves (an empty body, not null); an edge-on planar face gives its
/// boundary edges (dropped when `returnCoincident` is false); a face-on planar
/// face gives none. Compare against Fusion: the kernel's curve sets and their
/// order on curved faces.
#[test]
#[ignore = "needs differential confirmation"]
fn silhouette_tolerance_and_order() {
    use cw_brep::error::GenericErrorCode;
    use cw_math::eval::CurveEvaluator;
    let mgr = TemporaryBRepManager::get();

    // Cylinder across its axis: two lines, +Y first (the crate's order).
    let cyl = mgr
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.0,
            Point3::new(0.0, 0.0, 2.0),
            1.0,
        )
        .expect("the cylinder builds")
        .expect("a cylinder is not degenerate");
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

    // The sign of the view does not matter (always the parallel view).
    let neg = mgr
        .create_silhouette_curves(&cyl, cyl.faces()[0], Vector3::new(-1.0, 0.0, 0.0), true)
        .expect("the −X view builds");
    assert_eq!(neg.edges().len(), 2);

    // Cone and torus: no analytic silhouette at this layer — no curves.
    let cone = mgr
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 0.5)
        .expect("the cone builds")
        .expect("a cone is not degenerate");
    let cone_out = mgr
        .create_silhouette_curves(&cone, cone.faces()[0], Vector3::X, true)
        .expect("the cone call builds");
    assert!(cone_out.edges().is_empty() && cone_out.faces().is_empty());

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

/// Outline tolerance clamping (§8 `createProjectedBodyOutline`, item 14): the
/// crate passes `tolerance` unchanged; the negative-means-default rule (1/1000
/// of the bbox diagonal) and the 1e-6 threshold live in the kernel call
/// (`SMI_APPROX_OUTLINE::set_tolerance`). The recorded probes cannot
/// distinguish internal clamping on a straight outline. The crate's current
/// choices, pinned here: the box outline is the identical single rectangle at
/// every probed tolerance (−1, 0, 1e−9, 1e−6, 2e−6) with no approximation, and
/// the sphere outline is the identical great-circle face at the same
/// tolerances (its silhouette circle is parallel to the projection plane, so
/// it projects exactly). Compare against Fusion: a curved, non-parallel
/// silhouette at tolerances across the 1e-6 threshold — unreachable for the
/// primitive silhouettes at this layer, which is exactly what is open.
#[test]
#[ignore = "needs differential confirmation"]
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
