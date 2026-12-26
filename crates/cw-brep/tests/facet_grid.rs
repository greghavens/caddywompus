//! A face's initial grid counts for analytic surfaces, from the kernel's formula: the
//! largest of the edge-length steps, the surface's angle step, the normal-tolerance steps
//! and the chord-height steps, each truncated after adding 0.9.

use std::f64::consts::{FRAC_PI_2, TAU};

use cw_brep::facet::grid::{GridSettings, UvBox, analytic_scale, grid_counts};
use cw_geom::{Cylinder, Plane, Sphere, Surface, Torus};
use cw_math::{Point3, Vector3};

fn settings(surface_tol: f64, normal_tol: f64, max_edge_length: f64) -> GridSettings {
    GridSettings {
        surface_tol,
        max_edge_length,
        normal_tol,
        max_grid_lines: 512,
        min_u_lines: 0,
        min_v_lines: 0,
        min_edge_length: 0.0,
    }
}

fn uv(u0: f64, u1: f64, v0: f64, v1: f64) -> UvBox {
    UvBox {
        empty: false,
        u0,
        v0,
        u1,
        v1,
    }
}

fn counts(s: &Surface, b: UvBox, g: GridSettings) -> (i32, i32) {
    let scale = analytic_scale(s, &b).expect("scale").expect("analytic");
    grid_counts(&b, &scale, &g)
}

/// A unit sphere at 0.01 cm and 15°: down u (π) the normal steps win, 12 against 11
/// chord steps and 4 quarter-turns; round v (2π) 24 against 23.
#[test]
fn sphere() {
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).expect("sphere"));
    let b = uv(-FRAC_PI_2, FRAC_PI_2, 0.0, TAU);
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 0.0)), (12, 24));
    // Without tolerances only the angle steps remain: π/(π/4) and 2π/(π/2).
    assert_eq!(counts(&s, b, settings(0.0, 0.0, 0.0)), (4, 4));
}

/// A radius-2 cylinder: one interval along its straight generators; round it the chord
/// steps win at 0.01 cm (32 against 24 normal steps).
#[test]
fn cylinder() {
    let s = Surface::Cylinder(
        Cylinder::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1.0), 2.0).expect("cylinder"),
    );
    let b = uv(0.0, 2.5, 0.0, TAU);
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 0.0)), (1, 32));
    // A 1 cm edge length cuts the 5 cm generators into 5 (⌊5 + 0.9⌋).
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 1.0)).0, 5);
}

/// A torus of radii 5 and 1: round the tube the normal steps win (24); round the axis the
/// outer radius 6 gives 55 chord steps.
#[test]
fn torus() {
    let s = Surface::Torus(
        Torus::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1.0), 5.0, 1.0).expect("torus"),
    );
    let b = uv(0.0, TAU, 0.0, TAU);
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 0.0)), (24, 55));
}

/// A plane is one interval each way unless an edge length cuts it: 10 by 4 at 3 cm gives
/// ⌊10/3 + 0.9⌋ = 4 and ⌊4/3 + 0.9⌋ = 2; the grid limit and minimum lines bound it.
#[test]
fn plane() {
    let s =
        Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1.0)).expect("plane"));
    let b = uv(0.0, 10.0, 0.0, 4.0);
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 0.0)), (1, 1));
    assert_eq!(counts(&s, b, settings(0.01, 15.0, 3.0)), (4, 2));
    let mut g = settings(0.01, 15.0, 3.0);
    g.max_grid_lines = 3;
    g.min_u_lines = 7;
    // v takes the u minimum (7) and is then capped at 3; u keeps its 4, capped at 3.
    assert_eq!(counts(&s, b, g), (3, 3));
}

/// Balancing on the radius-2 cylinder at aspect 3: round it 32 cells of 2·2π/32 ≈ 0.39
/// cm; along it one 5 cm cell, more than 3 times that, so the generators are cut into
/// ⌊5/(3·0.39) + 0.9⌋ = 5. The scaling then makes a cell's two sides equal: u by
/// 1/(r·2) with r = (2π/32·2)/(0.5·2), v by 1/2.
#[test]
fn aspect_balancing() {
    use cw_brep::facet::grid::face_grid;
    let s = Surface::Cylinder(
        Cylinder::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1.0), 2.0).expect("cylinder"),
    );
    let b = uv(0.0, 2.5, 0.0, TAU);
    let scale = analytic_scale(&s, &b).expect("scale").expect("analytic");
    let g = face_grid(&b, &scale, &settings(0.01, 15.0, 0.0), 3.0);
    assert_eq!((g.u.n, g.v.n), (5, 32));
    assert!((g.u.spacing - 0.5).abs() < 1e-12);
    let r = (TAU / 32.0 * 2.0) / (0.5 * 2.0);
    assert!((g.scale.0 - 1.0 / (r * 2.0)).abs() < 1e-12);
    assert!((g.scale.1 - 0.5).abs() < 1e-12);
    // Without an aspect ratio the counts stay as laid.
    let plain = face_grid(&b, &scale, &settings(0.01, 15.0, 0.0), 0.0);
    assert_eq!((plain.u.n, plain.v.n), (1, 32));
}

/// The face settings from a refinement: a normal tolerance under 1° becomes 1°, the default
/// grid limit 512 stays 512 for a fresh working face (−1 face lines) and is raised to a
/// larger face count, a zero limit is that count kept between 512 and 4096, a helix gets
/// 4096, and a surface tolerance of exactly −1 takes the dynamic one.
#[test]
fn face_settings_from_the_refinement() {
    use cw_brep::facet::Refinement;
    let mut r = Refinement::default();
    r.set_normal_tol(0.5);
    r.set_surface_tol(-1.0);
    r.set_dynamic_surface_tol(0.02);
    let (s, aspect) = GridSettings::for_face(&r, -1, false);
    assert_eq!(s.normal_tol, 1.0);
    assert_eq!(s.surface_tol, 0.02);
    assert_eq!(s.max_grid_lines, 512);
    assert_eq!(aspect, r.grid_aspect_ratio());
    assert_eq!(GridSettings::for_face(&r, 700, false).0.max_grid_lines, 700);
    assert_eq!(GridSettings::for_face(&r, 700, true).0.max_grid_lines, 4096);
    r.set_max_grid_lines(0);
    assert_eq!(
        GridSettings::for_face(&r, 9000, false).0.max_grid_lines,
        4096
    );
    assert_eq!(GridSettings::for_face(&r, -1, false).0.max_grid_lines, 512);
    r.set_max_grid_lines(100);
    assert_eq!(
        GridSettings::for_face(&r, 9000, false).0.max_grid_lines,
        100
    );
}
