//! Geometry off the sketch plane: the `is2D` test of points and curves at its tolerance, and
//! a sketch turning 3D as soon as one of its entities leaves the plane.

use cw_math::{Matrix4, Point3};
use cw_sketch::creators::SplinePointArg;
use cw_sketch::{PointArg, Sketch, SketchEntity};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn raw(q: Point3) -> Option<PointArg> {
    Some(PointArg::Raw(q))
}

fn sketch() -> Sketch {
    Sketch::new("S", Matrix4::IDENTITY)
}

/// The `is2D` answers of the sketch's points in creation order, then of its curves.
fn flags(s: &Sketch) -> (Vec<bool>, Vec<bool>) {
    let mut points = Vec::new();
    let mut curves = Vec::new();
    for e in s.iter() {
        match e {
            SketchEntity::Point(q) => points.push(q.is2d()),
            SketchEntity::Curve(c) => curves.push(c.is2d()),
            SketchEntity::Text(_) => {}
        }
    }
    (points, curves)
}

#[test]
fn points_lines_circles_and_fitted_splines_at_the_tolerance() {
    // Recorded: up to 1e-6 off the plane counts as on it; 1.0000001e-6 does not. A fitted
    // spline is tested on the control points of its fitted curve, which overshoot the fit
    // points: fit points alternating 1e-6 above and below give a 3D spline.
    for (z, on) in [
        (1e-7, true),
        (5e-7, true),
        (1e-6, true),
        (1.0000001e-6, false),
        (1.5e-6, false),
        (-1.5e-6, false),
        (2e-6, false),
        (1e-5, false),
    ] {
        let mut s = sketch();
        s.add_point(Some(p(1.0, 2.0, z))).unwrap();
        assert_eq!(flags(&s), (vec![true, on], vec![]), "point z={z:e}");
        assert_eq!(s.is_3d(), !on);

        let mut s = sketch();
        s.add_line_by_two_points(raw(p(0.0, 0.0, z)), raw(p(3.0, 1.0, z)))
            .unwrap();
        assert_eq!(flags(&s), (vec![true, on, on], vec![on]), "line z={z:e}");
        assert_eq!(s.is_3d(), !on);

        // One end off the plane leaves the start on it; the line is 2D while the end is.
        let mut s = sketch();
        s.add_line_by_two_points(raw(p(0.0, 0.0, 0.0)), raw(p(3.0, 1.0, z)))
            .unwrap();
        // Recorded: the line itself stays 2D up to 2e-6 at one end, not at 1e-5.
        let line_on = z.abs() <= 2e-6;
        assert_eq!(
            flags(&s),
            (vec![true, true, on], vec![line_on]),
            "line end z={z:e}"
        );
        assert_eq!(s.is_3d(), !on);

        let mut s = sketch();
        s.add_circle_by_center_radius(raw(p(1.0, 1.0, z)), 2.0)
            .unwrap();
        assert_eq!(flags(&s), (vec![true, on], vec![on]), "circle z={z:e}");

        let mut s = sketch();
        let fit: Vec<SplinePointArg> = [
            p(0.0, 0.0, 0.0),
            p(1.0, 1.0, z),
            p(2.0, 0.0, -z),
            p(3.0, 1.0, z),
            p(4.0, 0.0, 0.0),
        ]
        .iter()
        .map(|q| SplinePointArg::Raw(*q))
        .collect();
        s.add_fitted_spline(&fit).unwrap();
        let (points, curves) = flags(&s);
        assert_eq!(
            points,
            vec![true, true, on, on, on, true],
            "spline points z={z:e}"
        );
        let curve_on = z.abs() < 1e-6;
        assert_eq!(curves, vec![curve_on], "spline z={z:e}");
        assert_eq!(s.is_3d(), !curve_on);
    }
}

#[test]
fn auto_constrain_refuses_a_3d_sketch() {
    let mut s = sketch();
    s.add_point(Some(p(1.0, 1.0, 0.0))).unwrap();
    assert!(s.create_auto_constrain_input().validate().is_ok());
    s.add_point(Some(p(1.0, 2.0, 1.0))).unwrap();
    assert_eq!(
        s.create_auto_constrain_input().validate(),
        Err(cw_sketch::SketchError::AutoConstrainInput("sketch_3d"))
    );
}
