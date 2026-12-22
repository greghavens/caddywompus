//! Unit tests of NURBS surfaces with exact golden values.

mod common;

use std::f64::consts::FRAC_1_SQRT_2;

use common::{cox_de_boor, p3};
use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_nurbs::{Direction, NurbsError, NurbsSurface, NurbsSurfaceProperties as Props};

fn bilinear() -> NurbsSurface {
    NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 1.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap()
}

/// A full cylinder of radius 1 and height 2: U runs around (rational quadratic circle, nine
/// control points), V along +Z.
fn cylinder() -> NurbsSurface {
    let ring = [
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let mut pts = Vec::new();
    let mut ws = Vec::new();
    for (i, &(x, y)) in ring.iter().enumerate() {
        let w = if i % 2 == 1 { FRAC_1_SQRT_2 } else { 1.0 };
        for z in [0.0, 2.0] {
            pts.push(p3(x, y, z));
            ws.push(w);
        }
    }
    NurbsSurface::create(
        2,
        1,
        9,
        2,
        &pts,
        &[
            0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &ws,
        Props::CLOSED | Props::RATIONAL,
        Props::OPEN | Props::RATIONAL,
    )
    .unwrap()
}

/// A bicubic patch with interior knots in both directions.
fn bicubic() -> NurbsSurface {
    let (nu, nv) = (6, 5);
    let mut pts = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let (x, y) = (i as f64, j as f64);
            pts.push(p3(x, y, (0.7 * x).sin() * (0.5 * y).cos() + 0.1 * x * y));
        }
    }
    NurbsSurface::create(
        3,
        3,
        nu,
        nv,
        &pts,
        &[0.0, 0.0, 0.0, 0.0, 0.4, 0.7, 1.0, 1.0, 1.0, 1.0],
        &[0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap()
}

fn reference(s: &NurbsSurface, u: f64, v: f64) -> Point3 {
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let (eu, ev) = (s.knots_u()[nu], s.knots_v()[nv]);
    let mut num = Vector3::ZERO;
    let mut den = 0.0;
    for i in 0..nu {
        let bu = cox_de_boor(i, s.degree_u(), s.knots_u(), u, eu);
        for j in 0..nv {
            let bv = cox_de_boor(j, s.degree_v(), s.knots_v(), v, ev);
            let w = s.weights().map_or(1.0, |w| w[i * nv + j]);
            num += s.control_point(i, j).as_vector() * (bu * bv * w);
            den += bu * bv * w;
        }
    }
    (num / den).as_point()
}

fn grid() -> impl Iterator<Item = (f64, f64)> {
    (0..=10).flat_map(|i| (0..=10).map(move |j| (i as f64 / 10.0, j as f64 / 10.0)))
}

#[test]
fn bilinear_golden_values() {
    let s = bilinear();
    let d = s.evaluate(Point2::new(0.5, 0.5), 3).unwrap();
    assert_eq!(d.point, p3(0.5, 0.5, 0.25));
    assert_eq!(d.du, Vector3::new(1.0, 0.0, 0.5));
    assert_eq!(d.dv, Vector3::new(0.0, 1.0, 0.5));
    assert_eq!(d.duv, Vector3::new(0.0, 0.0, 1.0));
    assert_eq!(d.duu, Vector3::ZERO);
    assert_eq!(d.dvv, Vector3::ZERO);
    assert_eq!(s.control_point(1, 1), p3(1.0, 1.0, 1.0));
    assert_eq!(s.properties_u(), Props::OPEN);
}

#[test]
fn evaluation_matches_reference() {
    for s in [bicubic(), cylinder()] {
        for (u, v) in grid() {
            let p = s.point_at(Point2::new(u, v)).unwrap();
            assert!(p.distance_to(reference(&s, u, v)) < 1e-12);
        }
    }
}

#[test]
fn derivatives_match_finite_differences() {
    let h = 1e-5;
    for s in [bicubic(), cylinder()] {
        for (u, v) in [(0.13, 0.27), (0.55, 0.61), (0.81, 0.33)] {
            let d = s.evaluate(Point2::new(u, v), 3).unwrap();
            let at = |a: f64, b: f64| s.evaluate(Point2::new(a, b), 2).unwrap();
            let (um, up) = (at(u - h, v), at(u + h, v));
            let (vm, vp) = (at(u, v - h), at(u, v + h));
            let close =
                |a: Vector3, b: Vector3, tol: f64| (a - b).length() < tol * a.length().max(1.0);
            assert!(close(d.du, (up.point - um.point) / (2.0 * h), 1e-6));
            assert!(close(d.dv, (vp.point - vm.point) / (2.0 * h), 1e-6));
            assert!(close(d.duu, (up.du - um.du) / (2.0 * h), 1e-5));
            assert!(close(d.duv, (vp.du - vm.du) / (2.0 * h), 1e-5));
            assert!(close(d.dvv, (vp.dv - vm.dv) / (2.0 * h), 1e-5));
            assert!(close(d.duuu, (up.duu - um.duu) / (2.0 * h), 1e-4));
            assert!(close(d.duuv, (vp.duu - vm.duu) / (2.0 * h), 1e-4));
            assert!(close(d.duvv, (up.dvv - um.dvv) / (2.0 * h), 1e-4));
            assert!(close(d.dvvv, (vp.dvv - vm.dvv) / (2.0 * h), 1e-4));
        }
    }
}

#[test]
fn cylinder_geometry() {
    let s = cylinder();
    for (u, v) in grid() {
        let p = s.point_at(Point2::new(u, v)).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-15);
        assert!((p.z - 2.0 * v).abs() < 1e-15);
    }
    let n = s.normal_at_parameter(Point2::new(0.1, 0.5)).unwrap();
    let p = s.point_at(Point2::new(0.1, 0.5)).unwrap();
    assert!((n - Vector3::new(p.x, p.y, 0.0)).length() < 1e-14);
    assert!(s.is_closed_in_u());
    assert!(!s.is_closed_in_v());
    // The clamped full circle in U has matching end rows and parallel end tangents.
    assert_eq!(
        s.properties_u(),
        Props::CLOSED | Props::PERIODIC | Props::RATIONAL
    );
    assert_eq!(s.properties_v(), Props::OPEN | Props::RATIONAL);
    assert!(s.singularities_u().is_empty());
}

#[test]
fn knot_insertion_and_elevation_preserve_shape() {
    let s = bicubic();
    let mut a = s.clone();
    assert_eq!(a.insert_knot(Direction::U, 0.25, 2).unwrap(), 2);
    assert_eq!(a.control_point_count_u(), 8);
    assert_eq!(a.insert_knot(Direction::V, 0.5, 5).unwrap(), 2);
    assert_eq!(a.control_point_count_v(), 7);
    let mut b = s.clone();
    b.elevate_degree(Direction::U, 1).unwrap();
    b.elevate_degree(Direction::V, 2).unwrap();
    assert_eq!((b.degree_u(), b.degree_v()), (4, 5));
    for (u, v) in grid() {
        let uv = Point2::new(u, v);
        let p = s.point_at(uv).unwrap();
        assert!(p.distance_to(a.point_at(uv).unwrap()) < 1e-12);
        assert!(p.distance_to(b.point_at(uv).unwrap()) < 1e-12);
    }
    assert!(a.insert_knot(Direction::U, 2.0, 1).is_err());
    assert_eq!(
        b.elevate_degree(Direction::V, 30),
        Err(NurbsError::InvalidArgument("degreeV"))
    );
}

#[test]
fn extract_reverse_transpose() {
    let s = bicubic();
    let e = s.extract(0.2, 0.9, 0.1, 0.6).unwrap();
    assert_eq!(e.u_range().start, 0.2);
    assert_eq!(e.v_range().end, 0.6);
    for (i, j) in (0..=6).flat_map(|i| (0..=6).map(move |j| (i, j))) {
        let uv = Point2::new(0.2 + 0.7 * i as f64 / 6.0, 0.1 + 0.5 * j as f64 / 6.0);
        assert!(s.point_at(uv).unwrap().distance_to(e.point_at(uv).unwrap()) < 1e-12);
    }
    assert!(s.extract(0.5, 0.4, 0.0, 1.0).is_err());

    let mut r = s.clone();
    r.reverse(Direction::U);
    let t = s.transposed();
    for (u, v) in grid() {
        let p = s.point_at(Point2::new(u, v)).unwrap();
        assert!(p.distance_to(r.point_at(Point2::new(1.0 - u, v)).unwrap()) < 1e-12);
        assert!(p.distance_to(t.point_at(Point2::new(v, u)).unwrap()) < 1e-12);
    }
    r.reverse(Direction::U);
    assert_eq!(r, s);
    assert_eq!(t.transposed(), s);
}

#[test]
fn iso_curves_are_exact() {
    let s = cylinder();
    let along_v = s.iso_curve(Direction::U, 0.3).unwrap();
    let along_u = s.iso_curve(Direction::V, 0.4).unwrap();
    assert_eq!(along_v.degree(), 1);
    assert_eq!(along_u.degree(), 2);
    assert!(along_u.is_rational());
    for i in 0..=10 {
        let t = i as f64 / 10.0;
        let a = s.point_at(Point2::new(0.3, t)).unwrap();
        assert!(a.distance_to(along_v.point_at(t).unwrap()) < 1e-14);
        let b = s.point_at(Point2::new(t, 0.4)).unwrap();
        assert!(b.distance_to(along_u.point_at(t).unwrap()) < 1e-14);
    }
}

#[test]
fn projection_round_trip() {
    for s in [bicubic(), cylinder()] {
        for (u, v) in [
            (0.1, 0.2),
            (0.45, 0.9),
            (0.77, 0.5),
            (0.0, 1.0),
            (1.0, 0.33),
        ] {
            let p = s.point_at(Point2::new(u, v)).unwrap();
            let uv = s.parameter_at_point(p).unwrap();
            assert!(
                s.point_at(uv).unwrap().distance_to(p) < 1e-9,
                "{u} {v} -> {uv:?}"
            );
        }
    }
    // A point off the cylinder has no parameter on it, but its closest parameters project
    // radially.
    let s = cylinder();
    assert_eq!(
        s.parameter_at_point(p3(0.0, 3.0, 1.5)),
        Err(EvalError::NoSolution)
    );
    let p = s.point_at(s.closest_parameters(p3(0.0, 3.0, 1.5))).unwrap();
    assert!(p.distance_to(p3(0.0, 1.0, 1.5)) < 1e-9);
}

#[test]
fn batch_points_match_single() {
    let s = bicubic();
    let uvs: Vec<Point2> = grid().map(|(u, v)| Point2::new(u, v)).collect();
    let mut out = vec![Point3::ORIGIN; uvs.len()];
    s.points_at(&uvs, &mut out).unwrap();
    for (uv, p) in uvs.iter().zip(&out) {
        assert_eq!(*p, s.point_at(*uv).unwrap());
    }
    assert!(s.points_at(&uvs, &mut out[..2]).is_err());
}

#[test]
fn transform_moves_surface() {
    let mut s = cylinder();
    let before = s.point_at(Point2::new(0.3, 0.3)).unwrap();
    s.transform_by(&Matrix4::from_translation(Vector3::new(0.0, 0.0, 5.0)))
        .unwrap();
    let after = s.point_at(Point2::new(0.3, 0.3)).unwrap();
    assert!((after - before - Vector3::new(0.0, 0.0, 5.0)).length() < 1e-14);
}

#[test]
fn elevation_guard_does_not_overflow() {
    let mut s = bilinear();
    let before = s.clone();
    assert_eq!(
        s.elevate_degree(Direction::V, usize::MAX),
        Err(NurbsError::InvalidArgument("degreeV"))
    );
    assert_eq!(s, before);
}

#[test]
fn surface_projection_is_globally_closest() {
    let s = bicubic();
    for q in [
        p3(1.0, 1.0, 3.0),
        p3(-1.0, 2.0, 0.0),
        p3(2.5, 0.5, -2.0),
        p3(0.3, 2.7, 1.0),
    ] {
        let uv = s.closest_parameters(q);
        let d = s.point_at(uv).unwrap().distance_to(q);
        let mut brute = f64::INFINITY;
        for i in 0..=300 {
            for j in 0..=300 {
                let p = s
                    .point_at(Point2::new(i as f64 / 300.0, j as f64 / 300.0))
                    .unwrap();
                brute = brute.min(p.distance_to(q));
            }
        }
        assert!(d <= brute + 1e-12, "{q:?}: {d} vs {brute}");
    }
}

#[test]
fn closure_compares_two_samples_only() {
    // Two U rows whose V iso curves differ only by a narrow tent over the V knots
    // 0.01..0.03. The closure test compares the two ends at two V parameters only (about
    // 0.375 and 0.625 of the range), so it does not see the tent.
    let vs = [0.0, 0.01, 0.02, 0.03, 1.0];
    let mut pts = Vec::new();
    for i in 0..2 {
        for (j, &y) in vs.iter().enumerate() {
            let z = if i == 1 && j == 2 { 1.0 } else { 0.0 };
            pts.push(p3(0.0, y, z));
        }
    }
    let s = NurbsSurface::create(
        1,
        1,
        2,
        5,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 0.01, 0.02, 0.03, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(s.is_closed_u());
    assert_eq!(s.properties_u(), Props::CLOSED);
    // The same rows without the tent do coincide.
    let mut flat = pts.clone();
    flat[7] = p3(0.0, 0.02, 0.0);
    let t = NurbsSurface::create(
        1,
        1,
        2,
        5,
        &flat,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 0.01, 0.02, 0.03, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(t.is_closed_u());
    // Its two U rows are the same line, so the U tangents at both ends vanish and pass the
    // parallel-tangent test: the direction is also periodic.
    assert_eq!(t.properties_u(), Props::CLOSED | Props::PERIODIC);
}

#[test]
fn homogeneous_points_and_evaluation() {
    // Non-rational surface: every homogeneous point carries weight 1, indexed U-major like
    // control_point.
    let s = bilinear();
    let hw = s.homogeneous_points();
    assert_eq!(hw.len(), 4);
    for i in 0..2 {
        for j in 0..2 {
            let p = s.control_point(i, j);
            assert_eq!(hw[i * 2 + j], [p.x, p.y, p.z, 1.0]);
        }
    }
    // Analytic values: the bilinear fixture is S(u, v) = (u, v, u·v), so Su = (1, 0, v) and
    // Sv = (0, 1, u); at (0.3, 0.7) the position is (0.3, 0.7, 0.21).
    let d = s.evaluate(Point2::new(0.3, 0.7), 1).unwrap();
    assert!(d.point.distance_to(p3(0.3, 0.7, 0.21)) < 1e-12);
    assert!((d.du - Vector3::new(1.0, 0.0, 0.7)).length() < 1e-12);
    assert!((d.dv - Vector3::new(0.0, 1.0, 0.3)).length() < 1e-12);

    // An interior knot repeated degree + 1 times is not held: the surface is stored empty.
    let j = NurbsSurface::create(
        1,
        1,
        4,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
            p3(6.0, 0.0, 0.0),
            p3(6.0, 1.0, 0.0),
        ],
        &[0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(j.is_empty());
    assert_eq!(j.point_at(Point2::new(0.25, 0.5)).unwrap(), Point3::ORIGIN);

    // Rational surface: the homogeneous points are the control points scaled by the weights.
    let c = cylinder();
    let data = c.get_data();
    let hw = c.homogeneous_points();
    assert_eq!(
        hw.len(),
        data.control_point_count_u * data.control_point_count_v
    );
    for idx in 0..hw.len() {
        let h = hw[idx];
        let w = data.weights[idx];
        assert!(
            (h[3] - w).abs() < 1e-12,
            "weight at {idx}: {} vs {}",
            h[3],
            w
        );
        let i = idx / data.control_point_count_v;
        let j = idx % data.control_point_count_v;
        let p = c.control_point(i, j);
        assert!((h[0] - w * p.x).abs() < 1e-12);
        assert!((h[1] - w * p.y).abs() < 1e-12);
        assert!((h[2] - w * p.z).abs() < 1e-12);
    }
}
