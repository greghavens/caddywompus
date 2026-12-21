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
