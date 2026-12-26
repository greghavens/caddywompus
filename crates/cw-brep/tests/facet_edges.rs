//! Edge faceting: the kernel's point counts along straight and circular edges.

use std::f64::consts::{PI, TAU};

use cw_brep::facet::edge::{EdgeFacetSettings, facet_edge};
use cw_geom::{Arc3D, Circle3D, Curve3D, Line3D};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

fn settings(surface_tol: f64, max_edge_length: f64, normal_tol: f64) -> EdgeFacetSettings {
    EdgeFacetSettings {
        surface_tol,
        max_edge_length,
        normal_tol,
        max_grid_lines: 512,
    }
}

/// A 10 cm line: whole without a maximum edge length, cut into ⌈10/3⌉ = 4 equal steps
/// with a 3 cm limit.
#[test]
fn straight_edges() {
    let line =
        Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(10.0, 0.0, 0.0)).expect("line"));
    let r = line.parameter_range();
    let whole = facet_edge(&line, r.start, r.end, &settings(0.0, 0.0, 15.0)).expect("facet");
    assert_eq!(whole.len(), 2);
    let cut = facet_edge(&line, r.start, r.end, &settings(0.0, 3.0, 15.0)).expect("facet");
    assert_eq!(cut.len(), 5);
    for (k, p) in cut.iter().enumerate() {
        assert!((p.point.x - 2.5 * k as f64).abs() < 1e-12);
    }
}

/// A full circle of radius 1: 15° gives 24 steps; a 0.01 cm surface tolerance alone
/// gives ⌈2π/√0.08⌉ = 23; unset tolerances fall back to 89°, 5 steps; a 0.1 cm edge
/// length gives ⌈2π/0.1⌉ = 63.
#[test]
fn circular_edges() {
    let circle = Curve3D::Circle(
        Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("circle"),
    );
    let count = |s: EdgeFacetSettings| facet_edge(&circle, 0.0, TAU, &s).expect("facet").len() - 1;
    assert_eq!(count(settings(0.01, 0.0, 15.0)), 24);
    assert_eq!(count(settings(0.01, 0.0, 0.0)), 23);
    assert_eq!(count(settings(0.0, 0.0, 0.0)), 5);
    assert_eq!(count(settings(0.0, 0.1, 0.0)), 63);
    let half = Curve3D::Arc(
        Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0, PI).expect("arc"),
    );
    let r = half.parameter_range();
    let points = facet_edge(&half, r.start, r.end, &settings(0.0, 0.0, 30.0)).expect("facet");
    assert_eq!(points.len(), 7);
}
