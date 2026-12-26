//! The kernel's general edge subdivision: forced depths, the depth reduction for sheet
//! edges and discontinuities, midpoints snapping to corners, and the geometric
//! discontinuity test.

use std::f64::consts::{PI, TAU};

use cw_brep::facet::discontinuity::discontinuities;
use cw_brep::facet::edge::{EdgeContext, EdgeFacetSettings, facet_edge, facet_edge_in};
use cw_geom::{Curve3D, Ellipse3D, NurbsCurve3, Polyline3D};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

fn settings(surface_tol: f64, normal_tol: f64) -> EdgeFacetSettings {
    EdgeFacetSettings {
        surface_tol,
        max_edge_length: 0.0,
        normal_tol,
        max_grid_lines: 512,
    }
}

fn polyline(points: &[(f64, f64)]) -> Curve3D {
    Curve3D::Polyline(
        Polyline3D::create(
            points
                .iter()
                .map(|&(x, y)| Point3::new(x, y, 0.0))
                .collect(),
        )
        .expect("polyline"),
    )
}

fn parameters(points: &[cw_brep::facet::edge::EdgePoint]) -> Vec<f64> {
    points.iter().map(|p| p.parameter).collect()
}

/// A straight two-point polyline between two faces: nine levels, one taken off for the
/// manifold edge, so only the top level is forced and the halves pass: 3 points. On a
/// sheet's open edge two levels come off and the top two are forced: 5 points.
#[test]
fn forced_depth_follows_the_coedges() {
    let line = polyline(&[(0.0, 0.0), (4.0, 0.0)]);
    let r = line.parameter_range();
    let s = settings(0.01, 15.0);
    let two = facet_edge(&line, r.start, r.end, &s).expect("facet");
    assert_eq!(parameters(&two), vec![0.0, 2.0, 4.0]);
    let sheet = EdgeContext {
        coedge_count: 1,
        ..EdgeContext::manifold()
    };
    let one = facet_edge_in(&line, r.start, r.end, &s, &sheet).expect("facet");
    assert_eq!(parameters(&one), vec![0.0, 1.0, 2.0, 3.0, 4.0]);
}

/// A spline whose two cubic spans share only position and tangent breaks in curvature at
/// its knot (1 of a 0–3 range). The break takes two levels off, so the top two are
/// forced; the first midpoint (1.5) snaps to the break, and with loose tolerances the
/// forced halves pass: 0, 0.5, 1, 2, 3. A polyline's corner is a tangent break (order 1).
#[test]
fn midpoints_snap_to_discontinuities() {
    let l = polyline(&[(0.0, 0.0), (3.0, 0.0), (3.0, 1.0)]);
    let corner = discontinuities(&l);
    assert_eq!(corner.len(), 1);
    assert_eq!(corner[0].order, 1);
    assert!((corner[0].parameter - 3.0).abs() < 1e-12);

    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 1.0, 0.0),
        Point3::new(6.0, 1.0, 0.0),
        Point3::new(9.0, 0.5, 0.0),
        Point3::new(12.0, 0.0, 0.0),
    ];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 3.0, 3.0, 3.0, 3.0];
    let c =
        Curve3D::Nurbs(NurbsCurve3::create_non_rational(&pts, 3, &knots, false).expect("spline"));
    let d = discontinuities(&c);
    assert_eq!(d.len(), 1);
    assert!((d[0].parameter - 1.0).abs() < 1e-12);
    let got = facet_edge(&c, 0.0, 3.0, &settings(10.0, 89.0)).expect("facet");
    assert_eq!(parameters(&got), vec![0.0, 0.5, 1.0, 2.0, 3.0]);
}

/// A knot inserted into a single cubic span changes nothing geometrically, so the test
/// finds no discontinuity there; two cubic spans joined with only their positions and
/// tangent directions shared break in curvature (order 2).
#[test]
fn discontinuities_are_geometric() {
    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 2.0, 0.0),
        Point3::new(3.0, 2.0, 0.0),
        Point3::new(4.0, 0.0, 0.0),
    ];
    let mut bezier =
        NurbsCurve3::create_non_rational(&pts, 3, &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false)
            .expect("bezier");
    bezier.insert_knot(0.4, 1).expect("insert");
    assert!(discontinuities(&Curve3D::Nurbs(bezier)).is_empty());

    let joined = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 1.0, 0.0),
        Point3::new(6.0, 1.0, 0.0),
        Point3::new(7.0, 0.0, 0.0),
        Point3::new(8.0, -3.0, 0.0),
    ];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    let c = NurbsCurve3::create_non_rational(&joined, 3, &knots, false).expect("spline");
    let d = discontinuities(&Curve3D::Nurbs(c));
    assert_eq!(d.len(), 1);
    assert!((d[0].parameter - 1.0).abs() < 1e-12);
    assert_eq!(d[0].order, 2);
}

/// A 2:1 ellipse is cut at parameter midpoints only (it has no discontinuities), the
/// half-turn always forced; every span the test kept bows from its chord by no more than
/// the surface tolerance and turns by no more than the normal tolerance.
#[test]
fn ellipse_spans_meet_the_tolerances() {
    let e = Curve3D::Ellipse(
        Ellipse3D::create(
            Point3::ORIGIN,
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            2.0,
            1.0,
        )
        .expect("ellipse"),
    );
    let tol = 0.01;
    let pts = facet_edge(&e, 0.0, TAU, &settings(tol, 15.0)).expect("facet");
    let ts = parameters(&pts);
    assert!(ts.iter().any(|&t| (t - PI).abs() < 1e-12));
    for w in ts.windows(2) {
        let k = (w[1] - w[0]) / TAU;
        let d = (1.0 / k).log2();
        assert!(
            (d - d.round()).abs() < 1e-9,
            "span {k} is not a power of two"
        );
        let a = e.point_at(w[0]).expect("a");
        let b = e.point_at(w[1]).expect("b");
        let m = e.point_at(0.5 * (w[0] + w[1])).expect("m");
        let mid = Point3::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.z + b.z));
        assert!(m.distance_to(mid) <= tol + 1e-12);
        let ta = e.tangent(w[0]).expect("ta");
        let tb = e.tangent(w[1]).expect("tb");
        let cos = ta.dot(tb) / (ta.length() * tb.length());
        assert!(cos >= (15.0f64).to_radians().cos() - 1e-12);
    }
}

/// A uniform periodic cubic is C2 everywhere, its third derivative jumping at every knot;
/// only the knots strictly inside its range are reported (order 3), never the seam.
#[test]
fn periodic_seam_is_not_a_discontinuity() {
    let pts: Vec<Point3> = (0..6)
        .map(|i| {
            let a = f64::from(i) * TAU / 6.0;
            Point3::new(a.cos(), a.sin(), 0.0)
        })
        .collect();
    let knots = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
    let c = NurbsCurve3::create_non_rational(&pts, 3, &knots, true).expect("periodic");
    let r = c.parameter_range();
    let d = discontinuities(&Curve3D::Nurbs(c));
    assert!(!d.is_empty());
    for x in &d {
        assert_eq!(x.order, 3);
        assert!(r.start < x.parameter && x.parameter < r.end);
        assert!((x.parameter - x.parameter.round()).abs() < 1e-12);
    }
    let n = (r.end - r.start).round() as usize;
    assert_eq!(d.len(), n - 1);
}

/// A stored body's own discontinuity list stands in for the one found from the curve:
/// the spline above breaks in curvature at 1, but given an empty stored list it is cut as
/// a curve without breaks (no depth reduction, the first midpoint stays at 1.5: 0, 1.5,
/// 3), and given a break at 2 the top two levels are forced and the first midpoint snaps
/// to 2 (0, 1, 2, 2.5, 3).
#[test]
fn stored_discontinuities_replace_the_curves_own() {
    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
        Point3::new(3.0, 1.0, 0.0),
        Point3::new(6.0, 1.0, 0.0),
        Point3::new(9.0, 0.5, 0.0),
        Point3::new(12.0, 0.0, 0.0),
    ];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 3.0, 3.0, 3.0, 3.0];
    let c =
        Curve3D::Nurbs(NurbsCurve3::create_non_rational(&pts, 3, &knots, false).expect("spline"));
    let s = settings(10.0, 89.0);
    let with = |d: Vec<cw_brep::facet::discontinuity::Discontinuity>| {
        let ctx = EdgeContext {
            discontinuities: Some(d),
            ..EdgeContext::manifold()
        };
        parameters(&facet_edge_in(&c, 0.0, 3.0, &s, &ctx).expect("facet"))
    };
    assert_eq!(with(Vec::new()), vec![0.0, 1.5, 3.0]);
    let at_two = with(vec![cw_brep::facet::discontinuity::Discontinuity {
        parameter: 2.0,
        order: 2,
    }]);
    assert_eq!(at_two, vec![0.0, 1.0, 2.0, 2.5, 3.0]);
}

/// An edge's curve that a kernel file stores periodic is evaluated at any parameter, a
/// period away from its range included, as the kernel evaluates it; an ordinary curve
/// gives what its own evaluation gives.
#[test]
fn a_periodic_edge_curve_is_evaluated_a_period_away() {
    use cw_brep::facet::edge::evaluate_curve;
    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 0.0),
    ];
    let knots = [0.0, 0.0, 1.0, 2.0, 3.0, 3.0];
    let plain = NurbsCurve3::create_non_rational(&pts, 1, &knots, false).expect("loop");
    let wrapped = Curve3D::Nurbs(plain.clone().with_kernel_periodic(true));
    let plain = Curve3D::Nurbs(plain);
    for t in [0.25, 1.5, 2.75] {
        let at = evaluate_curve(&wrapped, t, 1).expect("in range");
        for k in [-2.0, 1.0, 3.0] {
            let away = evaluate_curve(&wrapped, t + 3.0 * k, 1).expect("a period away");
            assert!(away.point.distance_to(at.point) < 1e-12, "{t} {k}");
            assert!((away.d1 - at.d1).length() < 1e-12);
        }
        let own = plain.evaluate(t, 1).expect("plain");
        assert_eq!(
            evaluate_curve(&plain, t, 1).expect("plain").point,
            own.point
        );
    }
    assert_eq!(
        evaluate_curve(&plain, 4.0, 0).is_ok(),
        plain.evaluate(4.0, 0).is_ok()
    );
}
