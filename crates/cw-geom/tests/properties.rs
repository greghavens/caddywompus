//! Property tests: round trips, derivatives against finite differences, frames, transforms
//! and intersection results whose residuals from both inputs are asserted independently.

use std::f64::consts::TAU;

use cw_geom::{
    Arc3D, Circle2D, Circle3D, Cone, Curve3D, Cylinder, Ellipse2D, Ellipse3D, EllipticalArc3D,
    EllipticalCone, EllipticalCylinder, InfiniteLine3D, Line3D, Plane, Sphere, Surface,
    SurfaceIntersection, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};
use proptest::prelude::*;

fn point() -> impl Strategy<Value = Point3> {
    (-10.0..10.0f64, -10.0..10.0f64, -10.0..10.0f64).prop_map(|(x, y, z)| Point3::new(x, y, z))
}

fn direction() -> impl Strategy<Value = Vector3> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_map(|(x, y, z)| Vector3::new(x, y, z))
        .prop_filter("not too short", |v| v.length() > 0.2)
}

/// A unit axis and a unit vector perpendicular to it.
fn axes() -> impl Strategy<Value = (Vector3, Vector3)> {
    (direction(), direction())
        .prop_filter("independent", |(a, b)| {
            a.normalized().cross(b.normalized()).length() > 0.2
        })
        .prop_map(|(a, b)| {
            let z = a.normalized();
            let x = (b - z * b.dot(z)).normalized();
            (z, x)
        })
}

/// A rigid motion (rotation, optional mirror, translation) with a uniform scale.
fn similarity() -> impl Strategy<Value = Matrix4> {
    (axes(), point(), 0.5..2.0f64, any::<bool>()).prop_map(|((z, x), t, s, mirror)| {
        let y = z.cross(x) * if mirror { -1.0 } else { 1.0 };
        Matrix4::from_rows([
            [x.x * s, y.x * s, z.x * s, t.x],
            [x.y * s, y.y * s, z.y * s, t.y],
            [x.z * s, y.z * s, z.z * s, t.z],
            [0.0, 0.0, 0.0, 1.0],
        ])
    })
}

fn close(a: Point3, b: Point3, tol: f64) -> bool {
    a.distance_to(b) <= tol
}

/// Central difference of `f` at `t` against `d`, relative to the scale of the geometry.
fn fd_ok<F: Fn(f64) -> Point3>(f: F, t: f64, d: Vector3, scale: f64) -> bool {
    let h = 1e-5;
    let fd = (f(t + h) - f(t - h)) * (0.5 / h);
    (fd - d).length() <= 1e-6 * scale.max(1.0)
}

fn curves() -> impl Strategy<Value = Curve3D> {
    let circle = (point(), direction(), 0.1..5.0f64)
        .prop_map(|(c, n, r)| Curve3D::Circle(Circle3D::create_by_center(c, n, r).unwrap()));
    let arc = (point(), axes(), 0.1..5.0f64, -7.0..7.0f64, 0.1..6.0f64).prop_map(
        |(c, (n, x), r, s, sweep)| {
            Curve3D::Arc(Arc3D::create_by_center(c, n, x, r, s, s + sweep).unwrap())
        },
    );
    let ellipse = (point(), axes(), 0.5..5.0f64, 0.2..1.0f64).prop_map(|(c, (n, x), a, f)| {
        Curve3D::Ellipse(Ellipse3D::create(c, n, x, a, a * f).unwrap())
    });
    let earc = (
        point(),
        axes(),
        0.5..5.0f64,
        0.2..1.0f64,
        -7.0..7.0f64,
        0.1..6.0f64,
    )
        .prop_map(|(c, (n, x), a, f, s, sweep)| {
            Curve3D::EllipticalArc(
                EllipticalArc3D::create(c, n, x, a, a * f, s, s + sweep).unwrap(),
            )
        });
    let line = (point(), point())
        .prop_filter("distinct", |(a, b)| a.distance_to(*b) > 0.1)
        .prop_map(|(a, b)| Curve3D::Line(Line3D::create(a, b).unwrap()));
    let inf = (point(), direction())
        .prop_map(|(o, d)| Curve3D::InfiniteLine(InfiniteLine3D::create(o, d).unwrap()));
    prop_oneof![circle, arc, ellipse, earc, line, inf]
}

fn surfaces() -> impl Strategy<Value = Surface> {
    let plane =
        (point(), direction()).prop_map(|(o, n)| Surface::Plane(Plane::create(o, n).unwrap()));
    let cyl = (point(), direction(), 0.2..5.0f64)
        .prop_map(|(o, a, r)| Surface::Cylinder(Cylinder::create(o, a, r).unwrap()));
    let cone = (
        point(),
        direction(),
        0.2..5.0f64,
        0.1..1.3f64,
        any::<bool>(),
    )
        .prop_map(|(o, a, r, h, neg)| {
            Surface::Cone(Cone::create(o, a, r, if neg { -h } else { h }).unwrap())
        });
    let sphere =
        (point(), 0.2..5.0f64).prop_map(|(o, r)| Surface::Sphere(Sphere::create(o, r).unwrap()));
    let torus = (point(), direction(), 1.0..5.0f64, 0.1..0.9f64)
        .prop_map(|(o, a, big, f)| Surface::Torus(Torus::create(o, a, big, big * f).unwrap()));
    let ecyl = (point(), axes(), 0.5..5.0f64, 0.3..1.0f64).prop_map(|(o, (z, x), a, f)| {
        Surface::EllipticalCylinder(EllipticalCylinder::create(o, z, x, a, a * f).unwrap())
    });
    let econe = (point(), axes(), 0.5..5.0f64, 0.3..1.0f64, 0.1..1.2f64).prop_map(
        |(o, (z, x), a, f, h)| {
            Surface::EllipticalCone(EllipticalCone::create(o, z, x, a, a * f, h).unwrap())
        },
    );
    prop_oneof![plane, cyl, cone, sphere, torus, ecyl, econe]
}

/// How far `q` is from the surface. An elliptical cone without extents is bounded at
/// `u = ±1/sin h`, while a plane section follows the unbounded cone to the world box, so for it
/// this is the relative residual of the implicit equation `(X/ρa)² + (Y/ρb)² = 1` instead.
fn off_surface(s: &Surface, q: Point3) -> f64 {
    let Surface::EllipticalCone(k) = s else {
        return s.distance_to(q);
    };
    let (o, z, x, a, b, h) = k.get_data();
    let y = z.cross(x);
    let w = q - o;
    let (lx, ly, lz) = (w.dot(x), w.dot(y), w.dot(z));
    let t = h.tan();
    let (ra, rb) = (a + lz * t, b + lz * t * b / a);
    let r = ((lx / ra).powi(2) + (ly / rb).powi(2)).sqrt();
    (r - 1.0).abs() * ra.abs().min(rb.abs())
}

/// A parameter inside the curve's range (finite ranges are sampled, unbounded ones use
/// `[-5, 5]`).
fn param_in(c: &Curve3D, f: f64) -> f64 {
    let r = c.parameter_range();
    let (a, b) = if r.start.is_finite() && r.end.is_finite() {
        (r.start, r.end)
    } else {
        (-5.0, 5.0)
    };
    a + (b - a) * f
}

/// A `(u, v)` inside the surface's range, away from its bounds.
fn uv_in(s: &Surface, fu: f64, fv: f64) -> Point2 {
    let span = |r: cw_math::Interval, f: f64| -> f64 {
        match (r.start.is_finite(), r.end.is_finite()) {
            (true, true) => r.start + (r.end - r.start) * f,
            (true, false) => r.start + 0.1 + 5.0 * f,
            (false, true) => r.end - 0.1 - 5.0 * f,
            (false, false) => -5.0 + 10.0 * f,
        }
    };
    Point2::new(span(s.u_range(), fu), span(s.v_range(), fv))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    fn curve_point_parameter_round_trip(c in curves(), f in 0.0..1.0f64) {
        let t = param_in(&c, f);
        let p = c.point_at(t).unwrap();
        let back = c.parameter_at_point(p).unwrap();
        prop_assert!(close(c.point_at(back).unwrap(), p, 1e-9));
    }

    #[test]
    fn curve_derivatives_match_differences(c in curves(), f in 0.05..0.95f64) {
        let t = param_in(&c, f);
        let d = c.evaluate(t, 3).unwrap();
        let scale = d.d1.length() + d.d2.length() + d.d3.length();
        let p = |x: f64| c.evaluate(x, 0).unwrap().point;
        let d1 = |x: f64| Point3::ORIGIN + c.evaluate(x, 1).unwrap().d1;
        let d2 = |x: f64| Point3::ORIGIN + c.evaluate(x, 2).unwrap().d2;
        prop_assert!(fd_ok(p, t, d.d1, scale));
        prop_assert!(fd_ok(d1, t, d.d2, scale));
        prop_assert!(fd_ok(d2, t, d.d3, scale));
    }

    /// Lines and circular arcs invert their closed-form lengths. Ellipses are left out: the
    /// general search takes Newton steps on the speed at the current point and stops after
    /// 24 of them, so on an eccentric ellipse it can oscillate and return a parameter far from
    /// the inverse, as the reference does (see `eccentric_arc_length_search_does_not_invert`
    /// in `golden.rs`).
    #[test]
    fn curve_length_inverts(c in curves().prop_filter(
        "closed-form lengths",
        |c| !matches!(c, Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_)),
    ), f in 0.1..0.9f64) {
        let t0 = param_in(&c, 0.05);
        let t = param_in(&c, f);
        let len = c.length_between(t0, t).unwrap();
        let back = c.parameter_at_length(t0, len).unwrap();
        prop_assert!((back - t).abs() <= 1e-7 * (1.0 + t.abs()));
    }

    #[test]
    fn curve_transform_commutes(c in curves(), m in similarity(), f in 0.0..1.0f64) {
        let t = param_in(&c, f);
        let mut moved = c.clone();
        moved.transform_by(&m).unwrap();
        let expect = m.transform_point(c.point_at(t).unwrap());
        prop_assert!(close(moved.point_at(t).unwrap(), expect, 1e-9));
    }

    #[test]
    fn surface_point_parameter_round_trip(s in surfaces(), fu in 0.0..1.0f64, fv in 0.0..1.0f64) {
        let uv = uv_in(&s, fu, fv);
        let p = s.point_at(uv).unwrap();
        let back = s.parameter_at_point(p).unwrap();
        prop_assert!(close(s.point_at(back).unwrap(), p, 1e-8));
    }

    #[test]
    fn surface_derivatives_and_normals(s in surfaces(), fu in 0.05..0.95f64, fv in 0.05..0.95f64) {
        let uv = uv_in(&s, fu, fv);
        let d = s.evaluate(uv, 2).unwrap();
        let scale = d.du.length() + d.dv.length() + d.duu.length() + d.dvv.length();
        let at = |u: f64, v: f64| s.evaluate(Point2::new(u, v), 0).unwrap().point;
        prop_assert!(fd_ok(|u| at(u, uv.y), uv.x, d.du, scale));
        prop_assert!(fd_ok(|v| at(uv.x, v), uv.y, d.dv, scale));
        let du = |u: f64| Point3::ORIGIN + s.evaluate(Point2::new(u, uv.y), 1).unwrap().du;
        let dv = |v: f64| Point3::ORIGIN + s.evaluate(Point2::new(uv.x, v), 1).unwrap().dv;
        prop_assert!(fd_ok(du, uv.x, d.duu, scale));
        prop_assert!(fd_ok(dv, uv.y, d.dvv, scale));
        let n = s.normal_at_parameter(uv).unwrap();
        prop_assert!((n.length() - 1.0).abs() < 1e-12);
        prop_assert!(n.dot(d.du).abs() < 1e-9 * scale && n.dot(d.dv).abs() < 1e-9 * scale);
        // The normal follows du × dv on a plane and dv × du on every other surface (the
        // outward normal, with u along the axis or tube and v around it).
        let sign = if matches!(s, Surface::Plane(_)) { 1.0 } else { -1.0 };
        prop_assert!(sign * n.dot(d.du.cross(d.dv)) > 0.0);
    }

    #[test]
    fn surface_transform_commutes(s in surfaces(), m in similarity(), fu in 0.0..1.0f64, fv in 0.0..1.0f64) {
        let uv = uv_in(&s, fu, fv);
        let mut moved = s.clone();
        moved.transform_by(&m).unwrap();
        let expect = m.transform_point(s.point_at(uv).unwrap());
        // Every parameter lands on the image of its point: the axial parameter is in units
        // of the radius, which scales with the surface, and a mirror keeps the angles.
        let at = uv;
        prop_assert!(close(moved.point_at(at).unwrap(), expect, 1e-8));
    }

    #[test]
    fn plane_frame_is_right_handed(o in point(), n in direction()) {
        let p = Plane::create(o, n).unwrap();
        let (u, v, w) = (p.u_direction(), p.v_direction(), p.normal());
        prop_assert!((w - n.normalized()).length() < 1e-12);
        prop_assert!((u.cross(v) - w).length() < 1e-12);
        prop_assert!(u.dot(w).abs() < 1e-12 && v.dot(w).abs() < 1e-12);
    }

    #[test]
    fn line_surface_hits_lie_on_both(s in surfaces(), o in point(), d in direction()) {
        let line = InfiniteLine3D::create(o, d).unwrap();
        for q in line.intersect_with_surface(&s).unwrap().iter() {
            prop_assert!(s.distance_to(*q) < 1e-7, "off surface by {}", s.distance_to(*q));
            let t = line.parameter_at_point(*q).unwrap();
            prop_assert!(close(line.point_at(t).unwrap(), *q, 1e-7));
        }
    }

    #[test]
    fn curve_hits_lie_on_both(a in curves(), b in curves()) {
        let hits = match a {
            Curve3D::Line(l) => l.intersect_with_curve(&b),
            Curve3D::InfiniteLine(l) => l.intersect_with_curve(&b),
            _ => return Ok(()),
        };
        for q in hits.iter() {
            for c in [&a, &b] {
                let t = c.parameter_at_point(*q).unwrap();
                prop_assert!(close(c.point_at(t).unwrap(), *q, 1e-7));
            }
        }
    }

    #[test]
    fn plane_curve_hits_lie_on_both(o in point(), n in direction(), c in curves()) {
        let plane = Plane::create(o, n).unwrap();
        for q in plane.intersect_with_curve(&c).iter() {
            prop_assert!(plane.distance_to(*q) < 1e-7);
            let t = c.parameter_at_point(*q).unwrap();
            prop_assert!(close(c.point_at(t).unwrap(), *q, 1e-7));
        }
    }

    #[test]
    fn plane_section_hits_have_bounded_residuals(o in point(), n in direction(), s in surfaces(), f in 0.0..1.0f64) {
        let plane = Plane::create(o, n).unwrap();
        let Ok(hits) = plane.intersect_with_surface(&s) else { return Ok(()) };
        for h in hits.iter() {
            match h {
                SurfaceIntersection::Point(q) => {
                    prop_assert!(plane.distance_to(*q) < 1e-7 && s.distance_to(*q) < 1e-7);
                }
                SurfaceIntersection::Curve(c) => {
                    let q = c.point_at(param_in(c, f)).unwrap();
                    prop_assert!(plane.distance_to(q) < 1e-7, "off plane {}", plane.distance_to(q));
                    // Traced sections are fitted within at most 1e-3; analytic ones are exact.
                    let bound = if matches!(c, Curve3D::Nurbs(_)) && matches!(s, Surface::Torus(_)) {
                        1e-3
                    } else {
                        1e-6
                    };
                    let off = off_surface(&s, q);
                    prop_assert!(off < bound, "off surface {}", off);
                }
            }
        }
    }


    /// Completeness: a line through two points of a surface finds both of them (the
    /// properties above only check the hits that are returned).
    #[test]
    fn line_through_surface_points_finds_them(s in surfaces(), a in (0.0..1.0f64, 0.0..1.0f64), b in (0.0..1.0f64, 0.0..1.0f64)) {
        if matches!(s, Surface::Plane(_)) {
            return Ok(());
        }
        let p = s.point_at(uv_in(&s, a.0, a.1)).unwrap();
        let q = s.point_at(uv_in(&s, b.0, b.1)).unwrap();
        // A line lying on the surface (a generator) is an overlap and reports nothing.
        let mid = p + (q - p) * 0.5;
        if p.distance_to(q) <= 0.05 || s.distance_to(mid) <= 1e-6 {
            return Ok(());
        }
        let line = InfiniteLine3D::create(p, q - p).unwrap();
        let hits = line.intersect_with_surface(&s).unwrap();
        for want in [p, q] {
            prop_assert!(
                hits.iter().any(|h| h.distance_to(want) < 1e-6),
                "missing {want:?} in {hits:?}"
            );
        }
    }

    /// Completeness: a plane through a point of a curve finds that point.
    #[test]
    fn plane_through_curve_point_finds_it(c in curves(), f in 0.0..1.0f64, n in direction()) {
        let p = c.point_at(param_in(&c, f)).unwrap();
        let plane = Plane::create(p, n).unwrap();
        // Skip curves lying in (or parallel to) the plane: no points by convention.
        let lies_in = match c {
            Curve3D::Line(l) => n.normalized().dot(l.direction().normalized()).abs() < 1e-3,
            Curve3D::InfiniteLine(l) => n.normalized().dot(l.direction()).abs() < 1e-3,
            _ => {
                let q = c.point_at(param_in(&c, (f + 0.37) % 1.0)).unwrap();
                let r = c.point_at(param_in(&c, (f + 0.71) % 1.0)).unwrap();
                let normal = (q - p).cross(r - p);
                normal.length() < 1e-6 || normal.normalized().cross(n.normalized()).length() < 1e-3
            }
        };
        if lies_in {
            return Ok(());
        }
        let hits = plane.intersect_with_curve(&c);
        prop_assert!(hits.iter().any(|h| h.distance_to(p) < 1e-7), "missing {p:?} in {hits:?}");
    }

    /// Completeness: a line through a point of a curve finds that point.
    #[test]
    fn line_through_curve_point_finds_it(c in curves(), f in 0.0..1.0f64, d in direction()) {
        let p = c.point_at(param_in(&c, f)).unwrap();
        let line = InfiniteLine3D::create(p, d).unwrap();
        let parallel = match c {
            Curve3D::Line(l) => l.direction().normalized().cross(d.normalized()).length() <= 1e-3,
            Curve3D::InfiniteLine(l) => l.direction().cross(d.normalized()).length() <= 1e-3,
            _ => false,
        };
        if parallel {
            return Ok(());
        }
        let hits = line.intersect_with_curve(&c);
        prop_assert!(hits.iter().any(|h| h.distance_to(p) < 1e-7), "missing {p:?} in {hits:?}");
    }

    #[test]
    fn circle2d_three_points(c in (-5.0..5.0f64, -5.0..5.0f64), r in 0.2..5.0f64, a in 0.0..TAU, b in 0.5..2.0f64, k in 0.5..2.0f64) {
        let center = Point2::new(c.0, c.1);
        let at = |t: f64| center + Vector2::new(t.cos(), t.sin()) * r;
        let circle = Circle2D::create_by_three_points(at(a), at(a + b), at(a + b + k)).unwrap();
        prop_assert!(circle.center().distance_to(center) < 1e-9);
        prop_assert!((circle.radius() - r).abs() < 1e-9);
    }

    #[test]
    fn ellipse2d_closest_point(a in 0.5..5.0f64, f in 0.2..1.0f64, x in -8.0..8.0f64, y in -8.0..8.0f64) {
        let e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, a, a * f).unwrap();
        let p = Point2::new(x, y);
        let t = e.parameter_at_point(p).unwrap();
        let best = e.point_at(t).unwrap().distance_to(p);
        for i in 0..64 {
            let s = TAU * f64::from(i) / 64.0;
            prop_assert!(best <= e.point_at(s).unwrap().distance_to(p) + 1e-9);
        }
    }
}
