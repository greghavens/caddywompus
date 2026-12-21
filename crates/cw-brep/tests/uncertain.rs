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
