//! Shared test helpers: an independent reference evaluator and proptest strategies.

#![allow(dead_code)]

use cw_math::{Point2, Point3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties};
use proptest::prelude::*;

/// Cox–de Boor recursion for `N_{i,p}(t)` (right-continuous; the last span is closed at the
/// range end `end`).
pub fn cox_de_boor(i: usize, p: usize, knots: &[f64], t: f64, end: f64) -> f64 {
    if p == 0 {
        let (a, b) = (knots[i], knots[i + 1]);
        if (a <= t && t < b) || (t == end && b == end && a < b) {
            return 1.0;
        }
        return 0.0;
    }
    let mut r = 0.0;
    let d1 = knots[i + p] - knots[i];
    if d1 > 0.0 {
        r += (t - knots[i]) / d1 * cox_de_boor(i, p - 1, knots, t, end);
    }
    let d2 = knots[i + p + 1] - knots[i + 1];
    if d2 > 0.0 {
        r += (knots[i + p + 1] - t) / d2 * cox_de_boor(i + 1, p - 1, knots, t, end);
    }
    r
}

/// Reference point of a 3D NURBS curve at `t` (inside the range).
pub fn reference_point(c: &NurbsCurve3, t: f64) -> Point3 {
    let p = c.degree();
    let n = c.control_point_count();
    let end = c.knots()[n];
    let mut num = [0.0; 3];
    let mut den = 0.0;
    for i in 0..n {
        let b = cox_de_boor(i, p, c.knots(), t, end);
        let w = c.weights().map_or(1.0, |w| w[i]);
        let q = c.control_points()[i];
        num[0] += b * w * q.x;
        num[1] += b * w * q.y;
        num[2] += b * w * q.z;
        den += b * w;
    }
    Point3::new(num[0] / den, num[1] / den, num[2] / den)
}

/// Distance between two 3D points.
pub fn dist(a: Point3, b: Point3) -> f64 {
    a.distance_to(b)
}

/// A strategy for clamped knot vectors: degree `p`, `n` control points, interior knots from
/// the grid `k / 40` in (0, 1) with multiplicity up to `p`, ends 0 and 1.
pub fn clamped_knots(p: usize, n: usize) -> impl Strategy<Value = Vec<f64>> {
    let interior = n - p - 1;
    let pool: Vec<u32> = (1u32..40).flat_map(|k| std::iter::repeat_n(k, p)).collect();
    proptest::sample::subsequence(pool, interior).prop_map(move |v| {
        let mut k = vec![0.0; p + 1];
        k.extend(v.into_iter().map(|x| f64::from(x) / 40.0));
        k.extend(std::iter::repeat_n(1.0, p + 1));
        k
    })
}

/// A strategy for clamped knot vectors whose interior knots may reach full multiplicity
/// `p + 1` (a jump).
pub fn clamped_knots_with_jumps(p: usize, n: usize) -> impl Strategy<Value = Vec<f64>> {
    let interior = n - p - 1;
    let pool: Vec<u32> = (1u32..40)
        .flat_map(|k| std::iter::repeat_n(k, p + 1))
        .collect();
    proptest::sample::subsequence(pool, interior).prop_map(move |v| {
        let mut k = vec![0.0; p + 1];
        k.extend(v.into_iter().map(|x| f64::from(x) / 40.0));
        k.extend(std::iter::repeat_n(1.0, p + 1));
        k
    })
}

/// A random 3D curve with possible jumps (full-multiplicity interior knots) and widely
/// spread weights (0.01 to 100): degree 1 to 5, rational or not.
pub fn arb_curve_with_jumps() -> impl Strategy<Value = NurbsCurve3> {
    (1usize..=5, 0usize..8, any::<bool>()).prop_flat_map(|(p, extra, rational)| {
        let n = p + 1 + extra;
        (
            clamped_knots_with_jumps(p, n),
            proptest::collection::vec((-10.0f64..10.0, -10.0f64..10.0, -10.0f64..10.0), n),
            proptest::collection::vec(-2.0f64..2.0, n),
        )
            .prop_map(move |(knots, pts, lw)| {
                let pts: Vec<Point3> = pts
                    .into_iter()
                    .map(|(x, y, z)| Point3::new(x, y, z))
                    .collect();
                let ws: Vec<f64> = lw.into_iter().map(|e| 10f64.powf(e)).collect();
                if rational {
                    NurbsCurve3::create_rational(&pts, p, &knots, &ws, false).unwrap()
                } else {
                    NurbsCurve3::create_non_rational(&pts, p, &knots, false).unwrap()
                }
            })
    })
}

/// A random 3D curve: degree 1 to 5, rational or not.
pub fn arb_curve() -> impl Strategy<Value = NurbsCurve3> {
    (1usize..=5, 0usize..6, any::<bool>()).prop_flat_map(|(p, extra, rational)| {
        let n = p + 1 + extra;
        (
            clamped_knots(p, n),
            proptest::collection::vec((-10.0f64..10.0, -10.0f64..10.0, -10.0f64..10.0), n),
            proptest::collection::vec(0.3f64..3.0, n),
        )
            .prop_map(move |(knots, pts, ws)| {
                let pts: Vec<Point3> = pts
                    .into_iter()
                    .map(|(x, y, z)| Point3::new(x, y, z))
                    .collect();
                if rational {
                    NurbsCurve3::create_rational(&pts, p, &knots, &ws, false).unwrap()
                } else {
                    NurbsCurve3::create_non_rational(&pts, p, &knots, false).unwrap()
                }
            })
    })
}

/// A random surface: degrees 1 to 3, rational or not.
pub fn arb_surface() -> impl Strategy<Value = NurbsSurface> {
    (1usize..=3, 1usize..=3, 0usize..3, 0usize..3, any::<bool>()).prop_flat_map(
        |(pu, pv, eu, ev, rational)| {
            let (nu, nv) = (pu + 1 + eu, pv + 1 + ev);
            (
                clamped_knots(pu, nu),
                clamped_knots(pv, nv),
                proptest::collection::vec(
                    (-10.0f64..10.0, -10.0f64..10.0, -10.0f64..10.0),
                    nu * nv,
                ),
                proptest::collection::vec(0.3f64..3.0, nu * nv),
            )
                .prop_map(move |(ku, kv, pts, ws)| {
                    let pts: Vec<Point3> = pts
                        .into_iter()
                        .map(|(x, y, z)| Point3::new(x, y, z))
                        .collect();
                    let w: &[f64] = if rational { &ws } else { &[] };
                    NurbsSurface::create(
                        pu,
                        pv,
                        nu,
                        nv,
                        &pts,
                        &ku,
                        &kv,
                        w,
                        NurbsSurfaceProperties::OPEN,
                        NurbsSurfaceProperties::OPEN,
                    )
                    .unwrap()
                })
        },
    )
}

/// A 2D point helper.
pub fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// A 3D point helper.
pub fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}
