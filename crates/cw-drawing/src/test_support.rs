//! Bodies shared by the unit tests.

use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

/// An axis box `l` x `w` x `h` (cm) from the origin.
pub(crate) fn block(l: f64, w: f64, h: f64) -> BRepBody {
    let obb = OrientedBoundingBox3D::create(
        Point3::new(l / 2.0, w / 2.0, h / 2.0),
        Vector3::X,
        Vector3::Y,
        l,
        w,
        h,
    )
    .unwrap();
    TemporaryBRepManager::get().create_box(&obb).unwrap()
}

/// A block and a round boss of radius `r` standing 1 cm proud of the block's +Z face at its
/// centre.
pub(crate) fn block_and_boss(l: f64, w: f64, h: f64, r: f64) -> Vec<BRepBody> {
    let boss = TemporaryBRepManager::get()
        .create_cylinder_or_cone(
            Point3::new(l / 2.0, w / 2.0, h),
            r,
            Point3::new(l / 2.0, w / 2.0, h + 1.0),
            r,
        )
        .unwrap()
        .unwrap();
    vec![block(l, w, h), boss]
}
