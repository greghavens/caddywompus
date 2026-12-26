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

#[test]
fn spatial_perpendicular_keeps_length_and_midpoint() {
    let mut s = sketch();
    let moving = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(1., 2., 2.)))
        .unwrap();
    let fixed = s
        .add_line_by_two_points(raw(p(3., 0., 0.)), raw(p(5., 1., 0.)))
        .unwrap();
    s.add_perpendicular(Some(fixed), Some(moving)).unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(moving) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    assert!((l.direction().length() - 3.).abs() < 1e-10);
    assert!((l.start() + l.direction() * 0.5).distance_to(p(0.5, 1., 1.)) < 1e-10);
    assert!(l.end().distance_to(p(0.1262953, 1.7474093, 2.2456822)) < 1e-7);
}

#[test]
fn spatial_coincidence_projects_a_free_point_onto_the_line() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(1., 2., 2.)))
        .unwrap();
    let point = s.add_point(Some(p(4., 0., 1.))).unwrap();
    s.add_coincident(Some(point), Some(line)).unwrap();
    let Some(SketchEntity::Point(q)) = s.entity_by_id(point) else {
        panic!()
    };
    assert!(q.geometry().distance_to(p(2. / 3., 4. / 3., 4. / 3.)) < 1e-10);
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(line) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    assert_eq!(l.start(), p(0., 0., 0.));
    assert_eq!(l.end(), p(1., 2., 2.));
}

#[test]
fn collinear_lines_carry_the_moving_lines_axial_offset() {
    let mut s = sketch();
    let first = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(1., 2., 2.)))
        .unwrap();
    let second = s
        .add_line_by_two_points(raw(p(3., 0., 0.)), raw(p(4., 1., 3.)))
        .unwrap();
    s.add_collinear(Some(first), Some(second)).unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(second) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    let scale = 1. / 11_f64.sqrt();
    assert!(l.start().distance_to(p(scale, 2. * scale, 2. * scale)) < 1e-10);
    assert!((l.direction().length() - 11_f64.sqrt()).abs() < 1e-10);
}

#[test]
fn parallel_spatial_lines_have_a_stable_perpendicular() {
    let mut s = sketch();
    let first = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(1., 2., 2.)))
        .unwrap();
    let second = s
        .add_line_by_two_points(raw(p(3., 0., 0.)), raw(p(4., 2., 2.)))
        .unwrap();
    s.add_perpendicular(Some(first), Some(second)).unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(second) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    assert!(
        l.end()
            .distance_to(p(3.9472135955, 1.894427191, -0.11803398875))
            < 1e-9
    );
}

#[test]
fn free_points_project_between_planes() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(3., 1., 0.)))
        .unwrap();
    let circle = s
        .add_circle_by_center_radius(raw(p(0., 0., 1.)), 2.)
        .unwrap();
    for (curve, before, after) in [
        (line, p(1., 1., 2.), p(1.2, 0.4, 0.)),
        (circle, p(3., 0., 0.), p(2., 0., 1.)),
    ] {
        let point = s.add_point(Some(before)).unwrap();
        s.add_coincident(Some(point), Some(curve)).unwrap();
        let Some(SketchEntity::Point(q)) = s.entity_by_id(point) else {
            panic!()
        };
        assert!(q.geometry().distance_to(after) < 1e-9);
    }
}

#[test]
fn projected_dimensions_scale_a_spatial_segment() {
    use cw_sketch::DimensionOrientations::{Horizontal, Vertical};
    for (orientation, size) in [(Horizontal, 2.), (Vertical, 4.)] {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(1., 2., 2.)))
            .unwrap();
        let Some(SketchEntity::Curve(c)) = s.entity_by_id(line) else {
            panic!()
        };
        let ids = c.point_refs();
        let dim = s
            .add_distance_dimension(ids[0], ids[1], orientation, p(0., -1., 0.), true)
            .unwrap();
        s.set_dimension_value(dim.id(), size).unwrap();
        let Some(SketchEntity::Curve(c)) = s.entity_by_id(line) else {
            panic!()
        };
        let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
            panic!()
        };
        assert!(l.end().distance_to(p(2., 4., 4.)) < 1e-9);
    }
}

#[test]
fn spatial_offset_follows_the_common_normal() {
    let mut s = sketch();
    let a = s
        .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(3., 0., 0.)))
        .unwrap();
    let b = s
        .add_line_by_two_points(raw(p(0., 1., 2.)), raw(p(3., 1., 2.)))
        .unwrap();
    let dim = s.add_offset_dimension(a, b, p(1., 1., 0.), true).unwrap();
    assert!((dim.value() - 5_f64.sqrt()).abs() < 1e-9);
    s.set_dimension_value(dim.id(), 4.).unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(b) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    let y = 4. / 5_f64.sqrt();
    assert!(l.start().distance_to(p(0., y, 2. * y)) < 1e-9);
    assert!(l.end().distance_to(p(3., y, 2. * y)) < 1e-9);
}

#[test]
fn a_mixed_sketch_resizes_away_from_the_shared_endpoint() {
    use cw_sketch::{DimensionOrientations, SketchPointHandle};
    for attached in [true, false] {
        let mut s = sketch();
        let bottom = s
            .add_line_by_two_points(raw(p(0., 0., 0.)), raw(p(4., 0., 0.)))
            .unwrap();
        let endpoints = |s: &Sketch, id| {
            let Some(SketchEntity::Curve(c)) = s.entity_by_id(id) else {
                panic!()
            };
            (c.point_refs()[0], c.point_refs()[1])
        };
        let (start, end) = endpoints(&s, bottom);
        let shared = |id, pt| Some(PointArg::Handle(SketchPointHandle::new(s.id(), id, pt)));
        let junction = shared(end, p(4., 0., 0.));
        let side = s
            .add_line_by_two_points(junction, raw(p(4., 3., 0.)))
            .unwrap();
        let (a, b) = if attached {
            let top = endpoints(&s, side).1;
            (
                Some(PointArg::Handle(SketchPointHandle::new(
                    s.id(),
                    top,
                    p(4., 3., 0.),
                ))),
                raw(p(4., 3., 2.)),
            )
        } else {
            (raw(p(10., 0., 0.)), raw(p(10., 3., 2.)))
        };
        s.add_line_by_two_points(a, b).unwrap();
        let dim = s
            .add_distance_dimension(
                start,
                end,
                DimensionOrientations::Aligned,
                p(2., -1., 0.),
                true,
            )
            .unwrap();
        s.set_dimension_value(dim.id(), 5.).unwrap();
        let Some(SketchEntity::Curve(c)) = s.entity_by_id(bottom) else {
            panic!()
        };
        let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
            panic!()
        };
        assert_eq!(l.start(), p(-1., 0., 0.));
        assert_eq!(l.end(), p(4., 0., 0.));
    }
}

#[test]
fn spatial_angle_keeps_the_original_plane() {
    let mut s = sketch();
    let a = s
        .add_line_by_two_points(raw(Point3::ORIGIN), raw(p(3., 1., 0.)))
        .unwrap();
    let b = s
        .add_line_by_two_points(raw(Point3::ORIGIN), raw(p(1., 2., 2.)))
        .unwrap();
    let angle = s.add_angular_dimension(a, b, p(1., 1., 0.), true).unwrap();
    assert!((angle.value() - f64::from_bits(0x3ff0403498849211)).abs() < 1e-12);
    s.set_dimension_value(angle.id(), std::f64::consts::FRAC_PI_2)
        .unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(b) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    let d = l.direction();
    assert!((d.length() - 3.).abs() < 1e-9);
    assert!((3. * d.x + d.y).abs() < 1e-9);
    assert!((2. * d.x - 6. * d.y + 5. * d.z).abs() < 1e-9);
    assert!(d.z > 0.);
}

#[test]
fn angular_drive_preserves_a_vertical_shared_axis() {
    use cw_sketch::SketchPointHandle;
    let mut s = sketch();
    let z = s
        .add_line_by_two_points(raw(Point3::ORIGIN), raw(p(0., 0., 2.)))
        .unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(z) else {
        panic!()
    };
    let joint = SketchPointHandle::new(s.id(), c.point_refs()[0], Point3::ORIGIN);
    let b = s
        .add_line_by_two_points(Some(PointArg::Handle(joint)), raw(p(0., 1., 1.)))
        .unwrap();
    let angle = s.add_angular_dimension(z, b, Point3::ORIGIN, true).unwrap();
    s.set_dimension_value(angle.id(), std::f64::consts::FRAC_PI_2)
        .unwrap();
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(b) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Line(l) = c.geometry() else {
        panic!()
    };
    assert_eq!(l.start(), Point3::ORIGIN);
    assert!(l.end().distance_to(p(0., 2f64.sqrt(), 0.)) < 1e-9);
}

#[test]
fn concentric_circle_moves_to_the_tilted_arc() {
    let mut s = sketch();
    let circle = s
        .add_circle_by_center_radius(raw(Point3::ORIGIN), 2.)
        .unwrap();
    let arc = s
        .add_three_point_arc(
            PointArg::Raw(Point3::ORIGIN),
            p(1., 1., 1.),
            PointArg::Raw(p(2., 0., 0.)),
        )
        .unwrap();
    s.add_concentric(Some(circle), Some(arc)).unwrap();
    let Some(SketchEntity::Curve(a)) = s.entity_by_id(arc) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Arc(g) = a.geometry() else {
        panic!()
    };
    assert!(g.start_point().distance_to(p(2., 0., 0.)) < 1e-9);
    assert!(g.end_point().distance_to(Point3::ORIGIN) < 1e-9);
    let Some(SketchEntity::Curve(c)) = s.entity_by_id(circle) else {
        panic!()
    };
    let cw_sketch::CurveGeometry::Circle(g) = c.geometry() else {
        panic!()
    };
    assert!(g.center().distance_to(p(1., 0.25, 0.25)) < 1e-9);
    assert_eq!(g.radius(), 2.);
    assert_eq!(g.normal(), cw_math::Vector3::Z);
}
