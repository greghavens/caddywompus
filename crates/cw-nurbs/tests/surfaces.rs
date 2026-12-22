//! Unit tests of NURBS surfaces with exact golden values.

mod common;

use std::f64::consts::FRAC_1_SQRT_2;

use common::{cox_de_boor, p3};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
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
        Props::OPEN,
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
    let k = s.curvature(Point2::new(0.3, 0.5)).unwrap();
    // The geometry curvature formula pairs the u partials with the v normal terms; with a
    // straight v direction every normal term vanishes and both outputs are the -1e12
    // sentinel with a zero tangent.
    assert_eq!(k.max_curvature, -1e12);
    assert_eq!(k.min_curvature, -1e12);
    assert_eq!(k.max_tangent, Vector3::ZERO);
    assert!(s.is_closed_in_u());
    assert!(!s.is_closed_in_v());
    assert_eq!(s.properties_u(), Props::CLOSED | Props::RATIONAL);
    assert_eq!(s.properties_v(), Props::OPEN | Props::RATIONAL);
    assert!(s.singularities_u().is_empty());
}

#[test]
fn validation_errors() {
    let pts = bilinear().control_points().to_vec();
    let k = [0.0, 0.0, 1.0, 1.0];
    let o = Props::OPEN;
    let err = |r: Result<NurbsSurface, NurbsError>| r.unwrap_err();
    let ia = NurbsError::InvalidArgument;
    assert_eq!(
        err(NurbsSurface::create(0, 1, 2, 2, &pts, &k, &k, &[], o, o)),
        ia("degreeU")
    );
    assert_eq!(
        err(NurbsSurface::create(1, 0, 2, 2, &pts, &k, &k, &[], o, o)),
        ia("degreeV")
    );
    assert_eq!(
        err(NurbsSurface::create(2, 1, 2, 2, &pts, &k, &k, &[], o, o)),
        ia("controlPointCountU")
    );
    assert_eq!(
        err(NurbsSurface::create(1, 1, 2, 1, &pts, &k, &k, &[], o, o)),
        ia("controlPointCountV")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts[..3],
            &k,
            &k,
            &[],
            o,
            o
        )),
        ia("controlPoints")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k[..3],
            &k,
            &[],
            o,
            o
        )),
        ia("knotsU")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &[0.0, 1.0, 0.0, 1.0],
            &[],
            o,
            o
        )),
        ia("knotsV")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1, 1, 2, 2, &pts, &k, &k, &[1.0; 3], o, o
        )),
        ia("weights")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &k,
            &[1.0, 1.0, 0.0, 1.0],
            o,
            o
        )),
        ia("weights")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &k,
            &[],
            Props::from_bits(0x10),
            o
        )),
        ia("PropertiesV")
    );
    assert_eq!(
        err(NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &k,
            &[],
            o,
            Props::OPEN | Props::CLOSED
        )),
        ia("PropertiesV")
    );
    // A failed set leaves the surface unchanged.
    let mut s = bilinear();
    let before = s.clone();
    assert!(s.set(1, 1, 2, 2, &pts, &k, &k, &[1.0], o, o).is_err());
    assert_eq!(s, before);
    let data = s.get_data();
    assert_eq!(data.control_points, pts);
    assert_eq!(data.knots_u, k);
    assert!(data.weights.is_empty());
    assert_eq!(s.knot_count_u(), 4);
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
    r.reverse(Direction::U).unwrap();
    let t = s.transposed();
    for (u, v) in grid() {
        let p = s.point_at(Point2::new(u, v)).unwrap();
        assert!(p.distance_to(r.point_at(Point2::new(1.0 - u, v)).unwrap()) < 1e-12);
        assert!(p.distance_to(t.point_at(Point2::new(v, u)).unwrap()) < 1e-12);
    }
    r.reverse(Direction::U).unwrap();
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
    // A point off the cylinder projects radially.
    let s = cylinder();
    let uv = s.parameter_at_point(p3(0.0, 3.0, 1.5)).unwrap();
    let p = s.point_at(uv).unwrap();
    assert!(p.distance_to(p3(0.0, 1.0, 1.5)) < 1e-9);
}

#[test]
fn degenerate_boundary_is_singular() {
    // A cone-like patch: the whole first U row collapses to the apex.
    let apex = p3(0.0, 0.0, 1.0);
    let pts = [
        apex,
        apex,
        apex,
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(-1.0, 0.0, 0.0),
    ];
    let s = NurbsSurface::create(
        1,
        2,
        2,
        3,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.singularities_u().as_slice(), &[0.0]);
    assert!(s.singularities_v().is_empty());
}

#[test]
fn periodic_surface_wraps() {
    // Periodic uniform cubic in U (7 rows, the last 3 repeating the first 3), linear in V.
    let base = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
    let mut pts = Vec::new();
    for i in 0..7 {
        let (x, y) = base[i % 4];
        pts.push(p3(x, y, 0.0));
        pts.push(p3(x, y, 1.0));
    }
    let ku: Vec<f64> = (0..11).map(f64::from).collect();
    let s = NurbsSurface::create(
        3,
        1,
        7,
        2,
        &pts,
        &ku,
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::PERIODIC,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.period_u(), Some(4.0));
    assert_eq!(s.properties_u(), Props::PERIODIC);
    let a = s.point_at(Point2::new(3.5, 0.5)).unwrap();
    let b = s.point_at(Point2::new(11.5, 0.5)).unwrap();
    assert!(a.distance_to(b) < 1e-12);
    let anomaly = s.param_anomaly();
    assert_eq!(anomaly.periodicity_u.unwrap().period, 4.0);
    assert!(anomaly.periodicity_v.is_none());
    let e = s.extract(6.0, 4.0, 0.0, 1.0).unwrap();
    assert!(!e.is_periodic_u());
    for i in 0..=8 {
        let u = 6.0 + 0.25 * i as f64;
        let uv = Point2::new(u, 0.3);
        assert!(e.point_at(uv).unwrap().distance_to(s.point_at(uv).unwrap()) < 1e-12);
    }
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
fn periodic_extract_of_input_that_does_not_wrap() {
    // Flagged periodic in U but the rows do not repeat: extraction through the seam must not
    // panic and must reproduce the wrapped evaluation on both sides of the seam.
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 1.0),
    ];
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::PERIODIC,
        Props::OPEN,
    )
    .unwrap();
    let e = s.extract(0.75, 0.25, 0.0, 1.0).unwrap();
    assert_eq!(e.knots_u(), &[0.75, 0.75, 1.0, 1.0, 1.25, 1.25]);
    for (u, v) in [(0.8, 0.3), (0.95, 0.9), (1.1, 0.5), (1.25, 1.0)] {
        let uv = Point2::new(u, v);
        assert!(e.point_at(uv).unwrap().distance_to(s.point_at(uv).unwrap()) < 1e-15);
    }
}

#[test]
fn projective_transform_of_a_surface() {
    let proj = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.5, 1.0],
    ]);
    let s = bicubic();
    let mut t = s.clone();
    t.transform_by(&proj).unwrap();
    assert!(t.is_rational());
    for (u, v) in grid() {
        let p = s.point_at(Point2::new(u, v)).unwrap();
        let w = 1.0 + 0.5 * p.z;
        let expect = Point3::new(p.x / w, p.y / w, p.z / w);
        assert!(t.point_at(Point2::new(u, v)).unwrap().distance_to(expect) < 1e-12);
    }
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
        let uv = s.parameter_at_point(q).unwrap();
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
fn surface_projection_at_a_jump_is_publicly_evaluable() {
    // Degree 1 in U with a full-multiplicity knot at u = 1: two separate strips.
    let mut pts = Vec::new();
    for x in [0.0, 1.0, 10.0, 11.0] {
        pts.push(p3(x, 0.0, 0.0));
        pts.push(p3(x, 1.0, 0.0));
    }
    let s = NurbsSurface::create(
        1,
        1,
        4,
        2,
        &pts,
        &[0.0, 0.0, 1.0, 1.0, 2.0, 2.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let q = p3(1.0, 0.5, 0.0);
    let uv = s.parameter_at_point(q).unwrap();
    assert!(uv.x < 1.0, "{uv:?}");
    assert!(s.point_at(uv).unwrap().distance_to(q) < 1e-12);
}

#[test]
fn closure_sees_differences_between_uniform_samples() {
    // Two U rows whose V iso curves differ only by a narrow tent over the V knots
    // 0.01..0.03; uniform sampling over the whole V range misses it.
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
    assert!(!s.is_closed_u());
    assert_eq!(s.properties_u(), Props::OPEN);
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
    assert_eq!(t.properties_u(), Props::CLOSED);
}

#[test]
fn unclamped_boundary_collapse_is_singular() {
    // Uniform unclamped quadratic in U (knots 0..=6, range [2, 4]): the iso curve at u = 2 is
    // the midpoint of rows 0 and 1, which is the same point A for every V although the rows
    // themselves differ.
    let a = p3(1.0, 2.0, 3.0);
    let mut pts = Vec::new();
    for i in 0..4 {
        for k in 0..3 {
            let d = p3(k as f64, 1.0, -(k as f64));
            let p = match i {
                0 => p3(a.x + d.x, a.y + d.y, a.z + d.z),
                1 => p3(a.x - d.x, a.y - d.y, a.z - d.z),
                _ => p3(i as f64, k as f64, 0.5 * i as f64),
            };
            pts.push(p);
        }
    }
    let s = NurbsSurface::create(
        2,
        1,
        4,
        3,
        &pts,
        &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        &[0.0, 0.0, 0.5, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.singularities_u().as_slice(), &[2.0]);
    for v in [0.0, 0.3, 1.0] {
        assert!(s.point_at(Point2::new(2.0, v)).unwrap().distance_to(a) < 1e-14);
    }
}

#[test]
fn homogeneous_points_and_span_evaluation() {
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
    // Span evaluation at an interior point agrees with the general evaluation and with the
    // position/derivative from point_at.
    let (su, sv) = s.spans(0.3, 0.7);
    let d = s.eval_spans(su, sv, 0.3, 0.7, 1).unwrap();
    let m = s.eval_mapped(0.3, 0.7, 1);
    assert_eq!(d, m);
    let q = s.point_at(Point2::new(0.3, 0.7)).unwrap();
    assert!((d[0][0][0] - q.x).abs() < 1e-12);
    assert!((d[0][0][1] - q.y).abs() < 1e-12);
    assert!((d[0][0][2] - q.z).abs() < 1e-12);
    // Analytic values, independent of every entry point: the bilinear fixture is
    // S(u, v) = (u, v, u·v), so Su = (1, 0, v) and Sv = (0, 1, u); at (0.3, 0.7) the
    // position is (0.3, 0.7, 0.21). A shared wrong kernel cannot pass these.
    assert!((d[0][0][0] - 0.3).abs() < 1e-12);
    assert!((d[0][0][1] - 0.7).abs() < 1e-12);
    assert!((d[0][0][2] - 0.21).abs() < 1e-12);
    assert!((d[1][0][0] - 1.0).abs() < 1e-12);
    assert!(d[1][0][1].abs() < 1e-12);
    assert!((d[1][0][2] - 0.7).abs() < 1e-12);
    assert!(d[0][1][0].abs() < 1e-12);
    assert!((d[0][1][1] - 1.0).abs() < 1e-12);
    assert!((d[0][1][2] - 0.3).abs() < 1e-12);
    // The U derivative points along the central difference in U, with the right magnitude:
    // Su = (1, 0, 0.7) and a - b = (2h, 0, 1.4h), so the dot product is exactly 2.98h.
    // A derivative scaled by any factor (say 100) fails this.
    let h = 1e-6;
    let a = s.point_at(Point2::new(0.3 + h, 0.7)).unwrap();
    let b = s.point_at(Point2::new(0.3 - h, 0.7)).unwrap();
    let dot = d[1][0][0] * (a.x - b.x) + d[1][0][1] * (a.y - b.y) + d[1][0][2] * (a.z - b.z);
    assert!((dot - 2.98e-6).abs() < 1e-9);

    // Boundary case: at an interior knot of multiplicity equal to the degree the two sides
    // have different one-sided derivatives. The U direction is the degree-1 jump curve
    // x = [0, 1, 2, 6] on knots [0, 0, 0.5, 0.5, 1, 1]: the left piece has slope 2 and the
    // right piece slope 8, and the one-sided positions are 1 and 2. V is linear 0 -> 1, so
    // Sv = (0, 1, 0) on both sides. Each span stays evaluable at the knot itself.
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
    // At the knot itself the span lookup selects the right-hand span.
    assert_eq!(j.spans(0.5, 0.5), (3, 1));
    let (su_l, sv) = j.spans(0.4, 0.5);
    let (su_r, _) = j.spans(0.6, 0.5);
    let dl = j.eval_spans(su_l, sv, 0.5, 0.5, 1).unwrap();
    let dr = j.eval_spans(su_r, sv, 0.5, 0.5, 1).unwrap();
    assert_eq!(dl[0][0], [1.0, 0.5, 0.0]);
    assert_eq!(dr[0][0], [2.0, 0.5, 0.0]);
    assert_eq!(dl[1][0], [2.0, 0.0, 0.0]);
    assert_eq!(dr[1][0], [8.0, 0.0, 0.0]);
    assert_eq!(dl[0][1], [0.0, 1.0, 0.0]);
    assert_eq!(dr[0][1], [0.0, 1.0, 0.0]);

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

#[test]
fn eval_spans_checks_its_indices() {
    // Review finding 3: the public explicit-span evaluator rejects a span outside each
    // direction's active range (degree-1 span 0 underflows `span_u - degree_u` in the
    // kernel), a zero-width span and a parameter outside the selected span's closed
    // interval.
    let s = bilinear();
    // Span below the U active range [degree_u, count_u - 1] = [1, 1].
    assert!(matches!(
        s.eval_spans(0, 1, 0.3, 0.7, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    // Span above the V active range.
    assert!(matches!(
        s.eval_spans(1, 2, 0.3, 0.7, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    // Parameter outside the selected spans' closed intervals ([0, 1] in U).
    assert!(matches!(
        s.eval_spans(1, 1, 1.5, 0.7, 0),
        Err(NurbsError::InvalidArgument("parameter"))
    ));
    // A valid span still evaluates: the whole-surface oracle.
    let d = s.eval_spans(1, 1, 0.3, 0.7, 0).unwrap();
    let q = s.point_at(Point2::new(0.3, 0.7)).unwrap();
    assert!((d[0][0][0] - q.x).abs() < 1e-12);
    assert!((d[0][0][1] - q.y).abs() < 1e-12);
    assert!((d[0][0][2] - q.z).abs() < 1e-12);

    // The jump layout in V: knots [0, 0, 0.5, 0.5, 1, 1], the zero-width span 2 carries no
    // piece and both nonzero spans evaluate at the knot.
    let z = NurbsSurface::create(
        1,
        1,
        2,
        4,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(0.0, 0.0, 1.0),
            p3(0.0, 1.0, 1.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(1.0, 0.0, 1.0),
            p3(1.0, 1.0, 1.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(matches!(
        z.eval_spans(1, 2, 0.3, 0.5, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    let lo = z.eval_spans(1, 1, 0.3, 0.5, 0).unwrap();
    let hi = z.eval_spans(1, 3, 0.3, 0.5, 0).unwrap();
    // The two sides of the jump knot evaluate to different points: (0.3, 1, 0) vs (0.3, 0, 1).
    assert_ne!(lo[0][0], hi[0][0]);
}

#[test]
fn homogeneous_cache_rescues_an_overflowing_product() {
    // Review finding 4: create used to store the Inf of `weight · coordinate` when the
    // product overflowed (x = 1e308 with weights 2). A common power-of-two scale, halved
    // until every product is finite, keeps the geometry: homogeneous tuples are scale
    // invariant, so the stored cache, the Cartesian getters and evaluation all report the
    // same point.
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(1e308, 0.0, 0.0),
            p3(1e308, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[2.0, 2.0, 2.0, 2.0],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let hw = s.homogeneous_points();
    assert!(hw.iter().all(|h| h.iter().all(|c| c.is_finite())));
    assert_eq!(hw[0], [1e308, 0.0, 0.0, 1.0]);
    assert_eq!(s.control_points()[0].x, 1e308);
    // Bilinear blend at (0.5, 0.5): half of the first U row, exactly.
    let p = s.point_at(Point2::new(0.5, 0.5)).unwrap();
    assert_eq!(p.x, 5e307);
    assert_eq!(p.y, 0.0);
    assert_eq!(p.z, 0.0);
}

#[test]
fn homogeneous_cache_rescues_a_flushed_product() {
    // The smallest positive subnormal coordinate with weight 0.5 flushed its product
    // (2^-1075 rounds to zero) and stored a zero where the geometry has a nonzero point.
    // Enlarging the common scale while the flush count decreases keeps the coordinate.
    let sub = f64::from_bits(1);
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(sub, 0.0, 0.0),
            p3(sub, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.5, 0.5, 0.5, 0.5],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.homogeneous_points()[0], [sub, 0.0, 0.0, 1.0]);
    assert_eq!(s.control_points()[0].x, sub);
    // At the corner the surface is control point 0 exactly.
    let p = s.point_at(Point2::new(0.0, 0.0)).unwrap();
    assert_eq!(p.x, sub);
}

#[test]
fn projective_subnormal_weights_dehomogenise_component_wise() {
    // Review finding 4: the projective path accepted the tuple [1e-310, 0, 0, 1e-310],
    // where 1/w overflows: the reciprocal path produced (Inf, NaN, NaN) and component-wise
    // division produces the true quotient (1, 0, 0).
    let mut s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(1.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let m = Matrix4::from_rows([
        [1e-310, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1e-310],
    ]);
    s.transform_by(&m).unwrap();
    assert_eq!(s.homogeneous_points()[0], [1e-310, 0.0, 0.0, 1e-310]);
    assert_eq!(s.control_points()[0], Point3::new(1.0, 0.0, 0.0));
    // The constant plane at (1, 0, 0) evaluates exactly: the blended weight is subnormal.
    let p = s.point_at(Point2::new(0.5, 0.5)).unwrap();
    assert_eq!(p, Point3::new(1.0, 0.0, 0.0));
}

#[test]
fn reverse_reports_unrepresentable_knot_layouts() {
    // The curve fix's mechanism on a surface: the U-direction reversal mirrors an exterior
    // knot out of the finite range, which is refused with `invalid argument knots` and the
    // surface is left unchanged.
    let mut s = NurbsSurface::create(
        2,
        1,
        3,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
        ],
        &[-1e308, -9e307, 5e307, 6e307, 6.5e307, 7e307],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(matches!(
        s.reverse(Direction::U),
        Err(NurbsError::InvalidArgument("knots"))
    ));
    assert_eq!(s.knots_u(), &[-1e308, -9e307, 5e307, 6e307, 6.5e307, 7e307]);
    // A representable reversal still works: two reversals restore the surface exactly.
    let mut ok = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let original = ok.clone();
    ok.reverse(Direction::U).unwrap();
    ok.reverse(Direction::U).unwrap();
    assert_eq!(ok, original);
}

#[test]
fn reverse_rejects_a_collapsed_active_span() {
    // Re-review finding 2 (surface path): the same degree-1 layout along U — 0 and 1 both
    // mirror onto 1e20 with a legal multiplicity two, so validity passes, but the active
    // span [0, 1] mirrors to zero width. The U-direction reversal is refused with
    // `invalid argument knots` and the surface is left unchanged.
    let mut s = NurbsSurface::create(
        1,
        1,
        3,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
        ],
        &[-65536.0, 0.0, 1.0, 1e20, 2e20],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.knots_u(), &[-65536.0, 0.0, 1.0, 1e20, 2e20]);
    assert!(matches!(
        s.reverse(Direction::U),
        Err(NurbsError::InvalidArgument("knots"))
    ));
    assert_eq!(s.knots_u(), &[-65536.0, 0.0, 1.0, 1e20, 2e20]);
    // The control points are untouched too.
    assert_eq!(
        s.control_points(),
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
        ]
    );
}

#[test]
fn periodic_surface_mapping_survives_far_outside_parameters() {
    // Re-review finding 5 (surface path): `map_uv` shares the curve `wrap`, so the same
    // overflow of `t - start` turned the U mapping of a huge periodic domain into NaN.
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
        ],
        &[-1e308, -1e308, -9e307, -9e307],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::PERIODIC,
        Props::OPEN,
    )
    .unwrap();
    let r = s.u_range();
    let period = s.period_u().unwrap();
    let (u, v) = s.map_uv(1e308, 0.5);
    assert!(u.is_finite() && v.is_finite());
    assert!(
        (r.start..r.start + period).contains(&u),
        "map_uv u = {u} outside [{}, {})",
        r.start,
        r.start + period
    );
    let p = s.point_at(Point2::new(1e308, 0.5)).unwrap();
    assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
}
