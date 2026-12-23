//! Body mass properties: volume, centroid and inertia about the model origin, against
//! the closed forms of each solid.

use std::f64::consts::PI;

use cw_brep::{
    MassProperties, OrientedBoundingBox3D, TemporaryBRepManager, principal_moments_of_inertia,
};
use cw_math::{Point3, Vector3};

const ACCURACY: f64 = 0.01;

fn close(got: f64, want: f64, what: &str) {
    let scale = want.abs().max(1.0);
    assert!(
        (got - want).abs() <= 1e-9 * scale,
        "{what}: got {got}, want {want}"
    );
}

fn check(
    m: &MassProperties,
    volume: f64,
    centroid: [f64; 3],
    moments: [f64; 3],
    products: [f64; 3],
) {
    close(m.volume, volume, "volume");
    close(m.centroid.x, centroid[0], "centroid x");
    close(m.centroid.y, centroid[1], "centroid y");
    close(m.centroid.z, centroid[2], "centroid z");
    for k in 0..3 {
        close(m.moments[k], moments[k], "moment");
        close(m.products[k], products[k], "product");
    }
}

fn box_at(centre: Point3) -> MassProperties {
    let obb =
        OrientedBoundingBox3D::create(centre, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0).expect("box");
    TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("box body")
        .mass_properties(ACCURACY)
        .expect("mass")
}

/// A 2 × 3 × 4 box about the origin: volume 24, inertia V(b² + c²)/12 and so on, no
/// products.
#[test]
fn box_about_its_centre() {
    let m = box_at(Point3::ORIGIN);
    check(&m, 24.0, [0.0; 3], [50.0, 40.0, 26.0], [0.0; 3]);
}

/// The same box centred at (1, 2, 3): the inertia moves by the parallel-axis terms and
/// the products are the negated V·x·y, V·x·z and V·y·z.
#[test]
fn box_off_the_origin() {
    let m = box_at(Point3::new(1.0, 2.0, 3.0));
    check(
        &m,
        24.0,
        [1.0, 2.0, 3.0],
        [50.0 + 24.0 * 13.0, 40.0 + 24.0 * 10.0, 26.0 + 24.0 * 5.0],
        [-48.0, -72.0, -144.0],
    );
}

/// A cylinder of radius 1 from z = 0 to z = 2.
#[test]
fn cylinder() {
    let m = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
        .expect("cylinder")
        .mass_properties(ACCURACY)
        .expect("mass");
    let v = 2.0 * PI;
    let ixx = v * (3.0 + 4.0) / 12.0 + v;
    check(&m, v, [0.0, 0.0, 1.0], [ixx, ixx, v / 2.0], [0.0; 3]);
}

/// A frustum of radii 2 and 1 and height 3 along z.
#[test]
fn frustum() {
    let m = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 2.0, Point3::new(0.0, 0.0, 3.0), 1.0)
        .expect("cone")
        .mass_properties(ACCURACY)
        .expect("mass");
    let (r1, r2, h) = (2.0_f64, 1.0_f64, 3.0_f64);
    let v = PI * h / 3.0 * (r1 * r1 + r1 * r2 + r2 * r2);
    let zc = h * (r1 * r1 + 2.0 * r1 * r2 + 3.0 * r2 * r2) / (4.0 * (r1 * r1 + r1 * r2 + r2 * r2));
    // ∫(x² + y²) = π h (r1⁴ + r1³r2 + r1²r2² + r1r2³ + r2⁴)/10.
    let izz =
        PI * h * (r1.powi(4) + r1.powi(3) * r2 + r1 * r1 * r2 * r2 + r1 * r2.powi(3) + r2.powi(4))
            / 10.0;
    // ∫z² over the slices r(z) = r1 + (r2 − r1) z/h.
    let k = r2 - r1;
    let z2 = PI * (r1 * r1 * h.powi(3) / 3.0 + r1 * k * h.powi(3) / 2.0 + k * k * h.powi(3) / 5.0);
    let ixx = izz / 2.0 + z2;
    check(&m, v, [0.0, 0.0, zc], [ixx, ixx, izz], [0.0; 3]);
}

/// A sphere of radius 2 about (1, 0, 0).
#[test]
fn sphere() {
    let m = TemporaryBRepManager::get()
        .create_sphere(Point3::new(1.0, 0.0, 0.0), 2.0)
        .expect("sphere")
        .mass_properties(ACCURACY)
        .expect("mass");
    let v = 32.0 * PI / 3.0;
    let i = 0.4 * v * 4.0;
    check(&m, v, [1.0, 0.0, 0.0], [i, i + v, i + v], [0.0; 3]);
}

/// A torus of major radius 5 and minor radius 1 about z.
#[test]
fn torus() {
    let m = TemporaryBRepManager::get()
        .create_torus(Point3::ORIGIN, Vector3::Z, 5.0, 1.0)
        .expect("torus")
        .mass_properties(ACCURACY)
        .expect("mass");
    let v = 10.0 * PI * PI;
    let izz = v * (25.0 + 0.75);
    let ixx = v * (12.5 + 0.625);
    check(&m, v, [0.0; 3], [ixx, ixx, izz], [0.0; 3]);
}

/// A 2 × 3 × 4 box with a cylinder of radius 0.5 cut through it along z: the hole's
/// faces face inwards and subtract their solid.
#[test]
fn box_with_a_hole() {
    let manager = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0)
        .expect("box");
    let mut body = manager.create_box(&obb).expect("box body");
    let tool = manager
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, -3.0),
            0.5,
            Point3::new(0.0, 0.0, 3.0),
            0.5,
        )
        .expect("cylinder");
    assert!(
        manager
            .boolean_operation(Some(&mut body), Some(&tool), 0)
            .expect("cut")
    );
    let m = body.mass_properties(ACCURACY).expect("mass");
    let hole = PI * 0.25 * 4.0;
    // The hole's ∫(x² + y²) is V r²/2, its ∫z² is V h²/12, about the centred box.
    let izz = 26.0 - hole * 0.25 / 2.0;
    let ixx = 50.0 - (hole * 0.25 / 4.0 + hole * 16.0 / 12.0);
    let iyy = 40.0 - (hole * 0.25 / 4.0 + hole * 16.0 / 12.0);
    check(&m, 24.0 - hole, [0.0; 3], [ixx, iyy, izz], [0.0; 3]);
}

/// A box with a face removed is open: internal failure (code 2).
#[test]
fn open_body_fails() {
    let manager = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0)
        .expect("box");
    let mut body = manager.create_box(&obb).expect("box body");
    let first = body.faces()[0];
    assert!(manager.delete_faces(&mut body, &[first]).expect("delete"));
    let err = body.mass_properties(ACCURACY).expect_err("open body");
    assert_eq!(err.code() as i32, 2);
}

/// The off-origin box's principal moments are its central moments along X, Y and Z, in
/// the diagonal's order.
#[test]
fn principal_moments_of_an_axis_aligned_box() {
    let m = box_at(Point3::new(1.0, 2.0, 3.0));
    let p = principal_moments_of_inertia(m.volume, m.centroid, m.moments, m.products)
        .expect("principal");
    for (k, want) in [50.0, 40.0, 26.0].into_iter().enumerate() {
        close(p.moments[k], want, "principal moment");
    }
    for (axis, want) in p.axes.iter().zip([Vector3::X, Vector3::Y, Vector3::Z]) {
        assert!(axis.dot(want) > 1.0 - 1e-12, "axis {axis:?}");
    }
}

/// A box turned 30° about z keeps its central moments; the axes turn with it.
#[test]
fn principal_moments_of_a_turned_box() {
    let (s, c) = (30.0_f64.to_radians().sin(), 30.0_f64.to_radians().cos());
    let length = Vector3::new(c, s, 0.0);
    let width = Vector3::new(-s, c, 0.0);
    let obb =
        OrientedBoundingBox3D::create(Point3::new(1.0, 2.0, 3.0), length, width, 2.0, 3.0, 4.0)
            .expect("box");
    let m = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("box body")
        .mass_properties(ACCURACY)
        .expect("mass");
    let p = principal_moments_of_inertia(m.volume, m.centroid, m.moments, m.products)
        .expect("principal");
    let mut got = p.moments;
    got.sort_by(f64::total_cmp);
    for (g, want) in got.into_iter().zip([26.0, 40.0, 50.0]) {
        close(g, want, "principal moment");
    }
    for (k, axis) in p.axes.iter().enumerate() {
        let want = match p.moments[k] {
            v if (v - 50.0).abs() < 1e-6 => length,
            v if (v - 40.0).abs() < 1e-6 => width,
            _ => Vector3::Z,
        };
        assert!(axis.dot(want).abs() > 1.0 - 1e-9, "axis {k}: {axis:?}");
    }
}

/// Surface areas: the box's six faces, the cylinder's side and caps, the sphere and the
/// torus.
#[test]
fn surface_areas() {
    let manager = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0)
        .expect("box");
    close(
        manager.create_box(&obb).expect("box").area().expect("area"),
        52.0,
        "box",
    );
    let cylinder = manager
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
        .expect("cylinder");
    close(cylinder.area().expect("area"), 6.0 * PI, "cylinder");
    let sphere = manager.create_sphere(Point3::ORIGIN, 2.0).expect("sphere");
    close(sphere.area().expect("area"), 16.0 * PI, "sphere");
    let torus = manager
        .create_torus(Point3::ORIGIN, Vector3::Z, 5.0, 1.0)
        .expect("torus");
    close(torus.area().expect("area"), 20.0 * PI * PI, "torus");
}
