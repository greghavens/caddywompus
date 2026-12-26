//! The faceting settings: the kernel refinement record and the triangle mesh
//! calculator's settings.

use cw_brep::facet::{Refinement, TriangleMeshCalculator};
use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

/// A new refinement holds the kernel defaults.
#[test]
fn refinement_defaults() {
    let r = Refinement::default();
    assert_eq!(r.grid_mode(), 1);
    assert_eq!(r.triangulation_mode(), 3);
    assert_eq!(r.adjust_mode(), 0);
    assert_eq!(r.surface_mode(), 0);
    assert!(!r.grading_mode() && !r.postcheck_mode());
    assert_eq!(r.surface_tol(), -1.0);
    assert_eq!(r.normal_tol(), 15.0);
    assert_eq!(r.max_edge_length(), 0.0);
    assert_eq!(r.grid_aspect_ratio(), 0.0);
    assert_eq!(r.max_grid_lines(), 512);
    assert_eq!(r.calc_mode(), 1);
    assert_eq!(r.conversion_mode(), 0);
    assert_eq!(r.aspect_ratio(), 4.0);
    assert_eq!(r.ruled_alignment_tol(), 1f64.to_radians());
}

/// The packed modes are not masked and read back sign-extended; the legacy mode
/// rewrites the grid and triangulation modes.
#[test]
fn refinement_packed_modes() {
    let mut r = Refinement::default();
    r.set_grid_mode(9);
    assert_eq!(r.grid_mode(), -7);
    r.set_triangulation_mode(5);
    assert_eq!(r.triangulation_mode(), 5);
    r.set_surface_mode(3);
    assert_eq!(r.surface_mode(), 3);
    r.set_grading_mode(true);
    r.set_postcheck_mode(true);
    assert!(r.grading_mode() && r.postcheck_mode());
    let mut m = Refinement::default();
    m.set_mode(3);
    assert_eq!((m.grid_mode(), m.triangulation_mode()), (2, 0));
    m.set_mode(2);
    assert_eq!((m.grid_mode(), m.triangulation_mode()), (1, 2));
    m.set_max_grid_lines(-4);
    assert_eq!(m.max_grid_lines(), 0);
    m.set_aspect_ratio(2.5);
    assert_eq!(m.grid_aspect_ratio(), 2.5);
}

/// The calculator starts at 0; a quality sets the surface tolerance from the body box
/// diagonal; side length and aspect ratio share one value.
#[test]
fn calculator_settings() {
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 6.0)
        .expect("box");
    let body = TemporaryBRepManager::get().create_box(&obb).expect("box");
    let mut c = TriangleMeshCalculator::new();
    assert_eq!(
        (
            c.surface_tolerance(),
            c.max_side_length(),
            c.max_normal_deviation()
        ),
        (0.0, 0.0, 0.0)
    );
    c.set_quality(&body, 11).expect("quality");
    assert!((c.surface_tolerance() - 7.0 / 2048.0).abs() < 1e-15);
    for q in [7, 16] {
        let e = c.set_quality(&body, q).expect_err("out of range");
        assert_eq!(e.code() as i32, 3);
        assert_eq!(e.message(), "Invalid quality value.");
    }
    c.set_max_aspect_ratio(5.0).expect("aspect");
    assert_eq!(c.max_side_length(), 5.0);
    assert_eq!(
        c.set_max_side_length(1e-7).expect_err("tiny").code() as i32,
        3
    );
    assert_eq!(
        c.set_surface_tolerance(-1.0).expect_err("negative").code() as i32,
        3
    );
    assert_eq!(
        c.set_max_normal_deviation(f64::NAN)
            .expect_err("nan")
            .code() as i32,
        3
    );
    c.set_max_normal_deviation(0.25).expect("deviation");
    let s = c.faceter_settings().expect("settings");
    assert_eq!(s.max_aspect_ratio(), 5.0);
    assert_eq!(s.max_side_length(), 5.0);
    let r = s.refinement();
    assert_eq!(r.surface_tol(), c.surface_tolerance());
    assert_eq!(r.normal_tol(), 0.25);
    assert_eq!(r.max_edge_length(), 5.0);
    assert_eq!(r.grid_aspect_ratio(), 0.0);
}
