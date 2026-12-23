//! The contact sheet of two touching solids outside the prismatic class.

use std::f64::consts::PI;

use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

fn slab() -> cw_brep::BRepBody {
    // A 4 x 4 x 2 box about the origin: its top face is z = 1, over x and y in [-2, 2].
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 4.0, 4.0, 2.0)
        .expect("box");
    TemporaryBRepManager::get().create_box(&obb).expect("box body")
}

fn frustum(x: f64) -> cw_brep::BRepBody {
    // A cone frustum standing on z = 1 with a base of radius 1 centred at (x, 0).
    TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::new(x, 0.0, 1.0), 1.0, Point3::new(x, 0.0, 2.0), 0.5)
        .expect("frustum")
}

fn sheet_area(one: &cw_brep::BRepBody, two: &cw_brep::BRepBody) -> Option<f64> {
    TemporaryBRepManager::get()
        .contact_sheet(one, two)
        .expect("contact")
        .map(|s| s.area().expect("area"))
}

#[test]
fn a_cone_base_inside_a_box_face_touches_over_the_whole_disk() {
    let (cone, slab) = (frustum(0.0), slab());
    let a = sheet_area(&cone, &slab).expect("touching");
    assert!((a - PI).abs() < 1e-6, "cone first: {a}");
    let b = sheet_area(&slab, &cone).expect("touching");
    assert!((b - PI).abs() < 1e-6, "box first: {b}");
}

#[test]
fn a_cone_base_over_the_box_edge_touches_over_half_the_disk() {
    let (cone, slab) = (frustum(2.0), slab());
    let a = sheet_area(&cone, &slab).expect("touching");
    assert!((a - PI / 2.0).abs() < 1e-6, "cone first: {a}");
    let b = sheet_area(&slab, &cone).expect("touching");
    assert!((b - PI / 2.0).abs() < 1e-6, "box first: {b}");
}

#[test]
fn a_sphere_resting_on_a_box_touches_at_a_point_only() {
    let ball = TemporaryBRepManager::get()
        .create_sphere(Point3::new(0.0, 0.0, 2.0), 1.0)
        .expect("sphere");
    assert!(sheet_area(&ball, &slab()).is_none());
}

#[test]
fn a_cone_apart_from_the_box_does_not_touch() {
    let cone = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::new(0.0, 0.0, 1.5), 1.0, Point3::new(0.0, 0.0, 2.5), 0.5)
        .expect("frustum");
    assert!(sheet_area(&cone, &slab()).is_none());
}

#[test]
fn a_ball_in_a_matching_cavity_touches_over_its_whole_sphere() {
    let manager = TemporaryBRepManager::get();
    let ball = manager.create_sphere(Point3::ORIGIN, 1.0).expect("sphere");
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 4.0, 4.0, 4.0)
        .expect("box");
    let mut block = manager.create_box(&obb).expect("box body");
    assert!(manager
        .boolean_operation(Some(&mut block), Some(&ball), 0)
        .expect("subtract"));
    let a = sheet_area(&ball, &block).expect("touching");
    assert!((a - 4.0 * PI).abs() < 1e-6, "ball first: {a}");
    let b = sheet_area(&block, &ball).expect("touching");
    assert!((b - 4.0 * PI).abs() < 1e-6, "block first: {b}");
}
