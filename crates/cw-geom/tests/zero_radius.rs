//! Surfaces whose major radius is zero: evaluation, parametric range, plane sections and line
//! hits, checked against values recorded from the reference.

use std::f64::consts::PI;

use cw_geom::{
    Cone, Curve3D, Cylinder, EllipticalCone, InfiniteLine3D, Line3D, Plane, Surface,
    SurfaceIntersection,
};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point2, Point3, Vector3};

#[derive(Debug)]
enum Want {
    Err,
    Empty,
    Apex,
    NanLines(usize),
    NanArc(f64),
}
use Want::*;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn v(x: f64, y: f64, z: f64) -> Vector3 {
    Vector3::new(x, y, z)
}

fn surfaces() -> Vec<(&'static str, Surface)> {
    let o = Point3::ORIGIN;
    vec![
        (
            "cone",
            Surface::Cone(Cone::create(o, Vector3::Z, 0.0, PI / 6.0).unwrap()),
        ),
        (
            "cyl",
            Surface::Cylinder(Cylinder::create(o, Vector3::Z, 0.0).unwrap()),
        ),
        (
            "econe00",
            Surface::EllipticalCone(
                EllipticalCone::create(o, Vector3::Z, Vector3::X, 0.0, 0.0, PI / 6.0).unwrap(),
            ),
        ),
        (
            "econe01",
            Surface::EllipticalCone(
                EllipticalCone::create(o, Vector3::Z, Vector3::X, 0.0, 1.0, PI / 6.0).unwrap(),
            ),
        ),
    ]
}

#[test]
fn evaluation_is_the_origin_and_cone_ranges_are_nan() {
    for (name, s) in surfaces() {
        let q = s.point_at(Point2::new(1.0, 0.5)).unwrap();
        assert_eq!([q.x, q.y, q.z].map(f64::to_bits), [0u64; 3], "{name}");
        let r = s.reported_parametric_range().unwrap();
        assert_eq!((r.min.y, r.max.y), (-PI, PI), "{name}");
        if name == "cyl" {
            assert_eq!((r.min.x, r.max.x), (0.0, 0.0));
        } else {
            assert!(r.min.x.is_nan() && r.max.x.is_nan(), "{name}");
        }
    }
}

#[test]
fn sections_and_line_hits_match_the_reference() {
    let expect: Vec<(&str, Want)> = vec![
        ("cone_iline_axis_line", Apex),
        ("cone_iline_generator", Apex),
        ("cone_iline_miss_x", Err),
        ("cone_iline_miss_x_below", Err),
        ("cone_iline_parallel_axis", Err),
        ("cone_iline_skew", Err),
        ("cone_iline_through_apex", Apex),
        ("cone_plane_axis", Err),
        ("cone_plane_oblique_down", Err),
        ("cone_plane_oblique_up", Empty),
        ("cone_plane_off_axis", Empty),
        ("cone_plane_steep_up", Empty),
        ("cone_plane_through_apex_perp", Err),
        ("cone_plane_z3", Empty),
        ("cone_plane_zm3", Empty),
        ("cone_plane_zm3_flip", Empty),
        ("cone_seg_axis_line", Apex),
        ("cone_seg_generator", Apex),
        ("cone_seg_miss_x", Err),
        ("cone_seg_miss_x_below", Err),
        ("cone_seg_parallel_axis", Err),
        ("cone_seg_skew", Err),
        ("cone_seg_through_apex", Apex),
        ("cyl_iline_axis_line", Empty),
        ("cyl_iline_generator", Empty),
        ("cyl_iline_miss_x", Empty),
        ("cyl_iline_miss_x_below", Empty),
        ("cyl_iline_parallel_axis", Empty),
        ("cyl_iline_skew", Empty),
        ("cyl_iline_through_apex", Empty),
        ("cyl_plane_axis", NanLines(2)),
        ("cyl_plane_oblique_down", Empty),
        ("cyl_plane_oblique_up", Empty),
        ("cyl_plane_off_axis", Empty),
        ("cyl_plane_steep_up", Empty),
        ("cyl_plane_through_apex_perp", NanLines(2)),
        ("cyl_plane_z3", Empty),
        ("cyl_plane_zm3", Empty),
        ("cyl_plane_zm3_flip", Empty),
        ("cyl_seg_axis_line", Empty),
        ("cyl_seg_generator", Empty),
        ("cyl_seg_miss_x", Empty),
        ("cyl_seg_miss_x_below", Empty),
        ("cyl_seg_parallel_axis", Empty),
        ("cyl_seg_skew", Empty),
        ("cyl_seg_through_apex", Empty),
        ("econe00_iline_axis_line", Apex),
        ("econe00_iline_generator", Apex),
        ("econe00_iline_miss_x", Err),
        ("econe00_iline_miss_x_below", Err),
        ("econe00_iline_parallel_axis", Err),
        ("econe00_iline_skew", Err),
        ("econe00_iline_through_apex", Apex),
        ("econe00_plane_axis", Err),
        ("econe00_plane_oblique_down", Err),
        ("econe00_plane_oblique_up", Empty),
        ("econe00_plane_off_axis", Empty),
        ("econe00_plane_steep_up", Empty),
        ("econe00_plane_through_apex_perp", Err),
        ("econe00_plane_z3", Empty),
        ("econe00_plane_zm3", Empty),
        ("econe00_plane_zm3_flip", Empty),
        ("econe00_seg_axis_line", Apex),
        ("econe00_seg_generator", Apex),
        ("econe00_seg_miss_x", Err),
        ("econe00_seg_miss_x_below", Err),
        ("econe00_seg_parallel_axis", Err),
        ("econe00_seg_skew", Err),
        ("econe00_seg_through_apex", Apex),
        ("econe01_iline_axis_line", Apex),
        ("econe01_iline_generator", Apex),
        ("econe01_iline_miss_x", Err),
        ("econe01_iline_miss_x_below", Err),
        ("econe01_iline_parallel_axis", Err),
        ("econe01_iline_skew", Err),
        ("econe01_iline_through_apex", Apex),
        ("econe01_plane_axis", Err),
        ("econe01_plane_oblique_down", Err),
        ("econe01_plane_oblique_up", Empty),
        ("econe01_plane_off_axis", Empty),
        ("econe01_plane_steep_up", Empty),
        ("econe01_plane_through_apex_perp", Err),
        ("econe01_plane_z3", NanArc(3.0)),
        ("econe01_plane_zm3", Empty),
        ("econe01_plane_zm3_flip", NanArc(-3.0)),
        ("econe01_seg_axis_line", Apex),
        ("econe01_seg_generator", Apex),
        ("econe01_seg_miss_x", Err),
        ("econe01_seg_miss_x_below", Err),
        ("econe01_seg_parallel_axis", Err),
        ("econe01_seg_skew", Err),
        ("econe01_seg_through_apex", Apex),
    ];
    let planes = [
        ("z3", p(0.0, 0.0, 3.0), v(0.0, 0.0, 1.0)),
        ("zm3", p(0.0, 0.0, -3.0), v(0.0, 0.0, 1.0)),
        ("zm3_flip", p(0.0, 0.0, -3.0), v(0.0, 0.0, -1.0)),
        ("oblique_up", p(0.0, 0.0, 3.0), v(1.0, 0.0, 1.0)),
        ("oblique_down", p(0.0, 0.0, -3.0), v(1.0, 0.0, 1.0)),
        ("axis", p(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
        ("off_axis", p(1.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
        ("through_apex_perp", p(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0)),
        ("steep_up", p(0.0, 0.0, 3.0), v(1.0, 0.0, 0.2)),
    ];
    let s3 = 3f64.sqrt() / 2.0;
    let lines = [
        ("miss_x", p(-5.0, 1.0, 2.0), v(1.0, 0.0, 0.0)),
        ("miss_x_below", p(-5.0, 1.0, -2.0), v(1.0, 0.0, 0.0)),
        ("parallel_axis", p(1.0, 0.0, -5.0), v(0.0, 0.0, 1.0)),
        ("through_apex", p(-5.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
        ("generator", p(0.0, 0.0, 0.0), v(0.5, 0.0, s3)),
        ("skew", p(-5.0, 0.5, 1.0), v(1.0, 0.1, 0.2)),
        ("axis_line", p(0.0, 0.0, -5.0), v(0.0, 0.0, 1.0)),
    ];
    let surfs = surfaces();
    for (key, want) in expect {
        let (sn, rest) = key.split_once('_').unwrap();
        let s = &surfs.iter().find(|(n, _)| *n == sn).unwrap().1;
        let (kind, name) = rest.split_once('_').unwrap();
        match kind {
            "plane" => {
                let (_, o, n) = planes.iter().find(|(pn, ..)| *pn == name).unwrap();
                let got = Plane::create(*o, *n).unwrap().intersect_with_surface(s);
                match (&want, got) {
                    (Err, r) => assert!(r.is_err(), "{key}: {r:?}"),
                    (Empty, r) => assert!(r.unwrap().is_empty(), "{key}"),
                    (NanLines(k), r) => {
                        let r = r.unwrap();
                        assert_eq!(r.len(), *k, "{key}");
                        for h in r.iter() {
                            match h {
                                SurfaceIntersection::Curve(Curve3D::InfiniteLine(l)) => {
                                    let (o, d) = l.get_data();
                                    assert!(o.x.is_nan() && o.y.is_nan() && o.z.is_nan());
                                    assert!(d.x.is_nan() && d.y.is_nan() && d.z.is_nan());
                                }
                                other => panic!("{key}: {other:?}"),
                            }
                        }
                    }
                    (NanArc(z), r) => {
                        let r = r.unwrap();
                        assert_eq!(r.len(), 1, "{key}");
                        match &r[0] {
                            SurfaceIntersection::Curve(Curve3D::EllipticalArc(e)) => {
                                let (c, nn, m, a, b, s0, s1) = e.get_data();
                                assert_eq!((c.x, c.y, c.z), (0.0, 0.0, *z), "{key}");
                                assert!(nn.x.is_nan() && m.x.is_nan() && a.is_nan() && b.is_nan());
                                assert_eq!((s0, s1), (-PI, PI));
                            }
                            other => panic!("{key}: {other:?}"),
                        }
                    }
                    (w, r) => panic!("{key}: {w:?} vs {r:?}"),
                }
            }
            "iline" | "seg" => {
                let (_, o, d) = lines.iter().find(|(ln, ..)| *ln == name).unwrap();
                let got = if kind == "iline" {
                    InfiniteLine3D::create(*o, *d)
                        .unwrap()
                        .intersect_with_surface(s)
                } else {
                    Line3D::create(*o, *o + *d * 10.0)
                        .unwrap()
                        .intersect_with_surface(s)
                };
                match (&want, got) {
                    (Err, r) => assert!(r.is_err(), "{key}: {r:?}"),
                    (Empty, r) => assert!(r.unwrap().is_empty(), "{key}"),
                    (Apex, r) => {
                        let r = r.unwrap();
                        assert_eq!(r.as_slice(), &[Point3::ORIGIN], "{key}");
                    }
                    (w, r) => panic!("{key}: {w:?} vs {r:?}"),
                }
            }
            _ => unreachable!(),
        }
    }
}
