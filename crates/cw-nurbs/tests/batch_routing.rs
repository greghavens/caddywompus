//! Batch evaluation routed through cw-compute checked against the serial scalar path.
//!
//! Batches of at least the routing threshold (4096 elements, `COMPUTE_BATCH_MIN` in
//! `curve_eval.rs`) go through cw-compute's kernels; the comparison prefix stays far below the
//! threshold and therefore runs the serial per-element path. The routed writes must match the
//! serial ones bit for bit: the kernels mirror the reference basis recurrences exactly, and the
//! homogeneous assembly and quotient rule repeat `curve_hders_k` / `surface_hders_k` operation
//! for operation.

use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties as Props};

/// Routing threshold in `curve_eval.rs` (`COMPUTE_BATCH_MIN`).
const ROUTED_MIN: usize = 4096;

/// Batch size that routes through cw-compute.
const BATCH: usize = 2 * ROUTED_MIN;

/// Prefix used as the serial oracle (far below the routing threshold).
const ORACLE: usize = 64;

fn assert_pt_eq(a: &Point3, b: &Point3, ctx: &str) {
    assert!(
        a.x.to_bits() == b.x.to_bits()
            && a.y.to_bits() == b.y.to_bits()
            && a.z.to_bits() == b.z.to_bits(),
        "{ctx}: {a:?} != {b:?}"
    );
}

fn assert_vec_eq(a: &Vector3, b: &Vector3, ctx: &str) {
    assert!(
        a.x.to_bits() == b.x.to_bits()
            && a.y.to_bits() == b.y.to_bits()
            && a.z.to_bits() == b.z.to_bits(),
        "{ctx}: {a:?} != {b:?}"
    );
}

/// Clamped curve of the given degree, rational or not.
fn curve(degree: usize, rational: bool) -> NurbsCurve3 {
    let n = degree + 4;
    let interior = n - degree - 1;
    let mut knots = vec![0.0; degree + 1];
    for k in 0..interior {
        knots.push((k as f64 + 1.0) / (interior as f64 + 1.0));
    }
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    let pts: Vec<Point3> = (0..n)
        .map(|i| {
            Point3::new(
                i as f64 * 0.3,
                ((i * 7) % 5) as f64 * 0.2,
                (i % 3) as f64 * 0.1,
            )
        })
        .collect();
    if rational {
        let w: Vec<f64> = (0..n).map(|i| 0.5 + (i % 3) as f64 * 0.25).collect();
        NurbsCurve3::create_rational(&pts, degree, &knots, &w, false).unwrap()
    } else {
        NurbsCurve3::create_non_rational(&pts, degree, &knots, false).unwrap()
    }
}

/// Parameters spanning the curve's range: a low-discrepancy sequence plus the exact ends.
fn curve_params(c: &NurbsCurve3, count: usize) -> Vec<f64> {
    let lo = c.knots()[c.degree()];
    let hi = c.knots()[c.control_point_count()];
    let mut v: Vec<f64> = (0..count)
        .map(|i| lo + ((i as f64) * 0.618_033_988_749_894_9).rem_euclid(1.0) * (hi - lo))
        .collect();
    v.push(lo);
    v.push(hi);
    v
}

/// Clamped surface of the given degrees and control-point counts, rational or not.
fn surface(du: usize, dv: usize, cu: usize, cv: usize, rational: bool) -> NurbsSurface {
    let knots = |degree: usize, count: usize| -> Vec<f64> {
        let interior = count - degree - 1;
        let mut k = vec![0.0; degree + 1];
        for x in 0..interior {
            k.push((x as f64 + 1.0) / (interior as f64 + 1.0));
        }
        k.extend(std::iter::repeat_n(1.0, degree + 1));
        k
    };
    let pts: Vec<Point3> = (0..cu * cv)
        .map(|idx| {
            let (i, j) = (idx / cv, idx % cv);
            Point3::new(i as f64 * 0.4, j as f64 * 0.3, ((i * j) % 4) as f64 * 0.25)
        })
        .collect();
    let weights: Vec<f64> = (0..cu * cv)
        .map(|idx| 0.5 + ((idx * 3) % 5) as f64 * 0.25)
        .collect();
    NurbsSurface::create(
        du,
        dv,
        cu,
        cv,
        &pts,
        &knots(du, cu),
        &knots(dv, cv),
        if rational { &weights } else { &[] },
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap()
}

/// UV pairs spanning the surface's ranges.
fn surface_uvs(s: &NurbsSurface, count: usize) -> Vec<Point2> {
    let (ur, vr) = (s.u_range(), s.v_range());
    (0..count)
        .map(|i| {
            let fu = ((i as f64) * 0.754_877_666_204_758_3).rem_euclid(1.0);
            let fv = ((i as f64) * 0.569_840_290_998_053_2).rem_euclid(1.0);
            Point2::new(
                ur.start + fu * (ur.end - ur.start),
                vr.start + fv * (vr.end - vr.start),
            )
        })
        .collect()
}

#[test]
fn curve_points_at_routed_matches_serial() {
    for degree in [1, 2, 9] {
        for rational in [false, true] {
            let c = curve(degree, rational);
            let params = curve_params(&c, BATCH);
            let mut routed = vec![Point3::default(); params.len()];
            CurveEvaluator::points_at(&c, &params, &mut routed).unwrap();
            let mut serial = vec![Point3::default(); ORACLE];
            CurveEvaluator::points_at(&c, &params[..ORACLE], &mut serial).unwrap();
            for (i, (a, b)) in routed.iter().zip(&serial).enumerate() {
                assert_pt_eq(a, b, &format!("degree {degree}, rational {rational}, {i}"));
            }
        }
    }
}

#[test]
fn curve_derivative_batches_routed_match_serial() {
    // Degree 1 exercises orders above the degree (zero derivative rows); degree 9 the large
    // basis-buffer tier.
    for degree in [1, 9] {
        let c = curve(degree, true);
        let params = curve_params(&c, BATCH);
        let mut s0 = vec![Vector3::default(); ORACLE];
        CurveEvaluator::first_derivatives(&c, &params[..ORACLE], &mut s0).unwrap();
        let mut r0 = vec![Vector3::default(); params.len()];
        CurveEvaluator::first_derivatives(&c, &params, &mut r0).unwrap();
        for (i, (a, b)) in r0.iter().zip(&s0).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, first, {i}"));
        }
        let mut s1 = vec![Vector3::default(); ORACLE];
        CurveEvaluator::second_derivatives(&c, &params[..ORACLE], &mut s1).unwrap();
        let mut r1 = vec![Vector3::default(); params.len()];
        CurveEvaluator::second_derivatives(&c, &params, &mut r1).unwrap();
        for (i, (a, b)) in r1.iter().zip(&s1).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, second, {i}"));
        }
        let mut s2 = vec![Vector3::default(); ORACLE];
        CurveEvaluator::third_derivatives(&c, &params[..ORACLE], &mut s2).unwrap();
        let mut r2 = vec![Vector3::default(); params.len()];
        CurveEvaluator::third_derivatives(&c, &params, &mut r2).unwrap();
        for (i, (a, b)) in r2.iter().zip(&s2).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, third, {i}"));
        }
    }
}

#[test]
fn curve_tangents_routed_matches_serial() {
    let c = curve(9, false);
    let params = curve_params(&c, BATCH);
    let mut serial = vec![Vector3::default(); ORACLE];
    CurveEvaluator::tangents(&c, &params[..ORACLE], &mut serial).unwrap();
    let mut routed = vec![Vector3::default(); params.len()];
    CurveEvaluator::tangents(&c, &params, &mut routed).unwrap();
    for (i, (a, b)) in routed.iter().zip(&serial).enumerate() {
        assert_vec_eq(a, b, &format!("tangent {i}"));
    }
}

#[test]
fn surface_points_at_routed_matches_serial() {
    for (du, dv, cu, cv, rational) in [(2, 3, 5, 6, false), (9, 2, 12, 4, true)] {
        let s = surface(du, dv, cu, cv, rational);
        let uvs = surface_uvs(&s, BATCH);
        let mut routed = vec![Point3::default(); uvs.len()];
        SurfaceEvaluator::points_at(&s, &uvs, &mut routed).unwrap();
        let mut serial = vec![Point3::default(); ORACLE];
        SurfaceEvaluator::points_at(&s, &uvs[..ORACLE], &mut serial).unwrap();
        for (i, (a, b)) in routed.iter().zip(&serial).enumerate() {
            assert_pt_eq(
                a,
                b,
                &format!("surface ({du}, {dv}) rational {rational}, {i}"),
            );
        }
    }
}

#[test]
fn routed_batch_with_invalid_parameter_matches_serial_fallback() {
    // A routed batch that fails validation before any write: the serial loop reproduces the
    // historical partial state — every element before the bad one written, the bad one and
    // everything after untouched — and returns the same error.
    let c = curve(2, false);
    let mut params = curve_params(&c, BATCH);
    let bad = ROUTED_MIN / 2;
    params[bad] = f64::NAN;
    let mut got = vec![Point3::default(); params.len()];
    let err = CurveEvaluator::points_at(&c, &params, &mut got).unwrap_err();
    assert_eq!(err, EvalError::NonFinite);
    // Oracle: the same call one element shorter stays below the threshold and runs serially.
    let mut want = vec![Point3::default(); bad + 1];
    let serial_err = CurveEvaluator::points_at(&c, &params[..bad + 1], &mut want).unwrap_err();
    assert_eq!(err, serial_err);
    for i in 0..bad {
        assert_pt_eq(&got[i], &want[i], &format!("partial write {i}"));
    }
    assert_eq!(got[bad], Point3::default());
    assert_eq!(got[BATCH], Point3::default());
}
