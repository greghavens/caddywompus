//! Batch evaluation routed through cw-compute checked against the serial scalar path.
//!
//! Batches of at least the routing threshold (4096 elements, `COMPUTE_BATCH_MIN` in
//! `curve_eval.rs`) go through cw-compute's kernels; the serial oracle runs the same calls in
//! sub-threshold chunks (and short prefixes), far below the threshold, so the oracle always
//! takes the serial per-element path. The routed writes must match the serial ones bit for bit:
//! the kernels mirror the reference basis recurrences exactly, and the homogeneous assembly and
//! quotient rule repeat `curve_hders_k` / `surface_hders_k` operation for operation. Every test
//! also asserts on the routing counter, so a batch that silently fell back to the serial loop
//! fails instead of passing by comparing the same loop with itself.

use std::sync::{Mutex, OnceLock};

use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties as Props, routed_batch_count};

/// Routing threshold in `curve_eval.rs` (`COMPUTE_BATCH_MIN`).
const ROUTED_MIN: usize = 4096;

/// Batch size that routes through cw-compute.
const BATCH: usize = 2 * ROUTED_MIN;

/// Prefix used as the serial oracle (far below the routing threshold).
const ORACLE: usize = 64;

/// Serialises the tests that assert on the routing counter, so routed batches from other tests
/// running concurrently cannot inflate the delta.
fn counter_lock() -> &'static Mutex<()> {
    static LOCK: OnceLock<Mutex<()>> = OnceLock::new();
    LOCK.get_or_init(|| Mutex::new(()))
}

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
            let _lock = counter_lock().lock().unwrap();
            let before = routed_batch_count();
            let mut routed = vec![Point3::default(); params.len()];
            CurveEvaluator::points_at(&c, &params, &mut routed).unwrap();
            assert_eq!(routed_batch_count(), before + 1, "batch must route");
            // Serial oracle covering every element, including the exact ends: the same call
            // in sub-threshold chunks, each of which runs the serial per-element path.
            let mut serial = Vec::with_capacity(params.len());
            for chunk in params.chunks(ORACLE) {
                let mut buf = vec![Point3::default(); chunk.len()];
                CurveEvaluator::points_at(&c, chunk, &mut buf).unwrap();
                serial.extend_from_slice(&buf);
            }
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
        let _lock = counter_lock().lock().unwrap();
        let before = routed_batch_count();
        let mut r0 = vec![Vector3::default(); params.len()];
        CurveEvaluator::first_derivatives(&c, &params, &mut r0).unwrap();
        let mut r1 = vec![Vector3::default(); params.len()];
        CurveEvaluator::second_derivatives(&c, &params, &mut r1).unwrap();
        let mut r2 = vec![Vector3::default(); params.len()];
        CurveEvaluator::third_derivatives(&c, &params, &mut r2).unwrap();
        assert_eq!(routed_batch_count(), before + 3, "batches must route");
        // Serial oracle covering every element: the same calls in sub-threshold chunks.
        let mut s0 = Vec::with_capacity(params.len());
        let mut s1 = Vec::with_capacity(params.len());
        let mut s2 = Vec::with_capacity(params.len());
        for chunk in params.chunks(ORACLE) {
            let mut a = vec![Vector3::default(); chunk.len()];
            CurveEvaluator::first_derivatives(&c, chunk, &mut a).unwrap();
            s0.extend_from_slice(&a);
            let mut a = vec![Vector3::default(); chunk.len()];
            CurveEvaluator::second_derivatives(&c, chunk, &mut a).unwrap();
            s1.extend_from_slice(&a);
            let mut a = vec![Vector3::default(); chunk.len()];
            CurveEvaluator::third_derivatives(&c, chunk, &mut a).unwrap();
            s2.extend_from_slice(&a);
        }
        for (i, (a, b)) in r0.iter().zip(&s0).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, first, {i}"));
        }
        for (i, (a, b)) in r1.iter().zip(&s1).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, second, {i}"));
        }
        for (i, (a, b)) in r2.iter().zip(&s2).enumerate() {
            assert_vec_eq(a, b, &format!("degree {degree}, third, {i}"));
        }
    }
}

#[test]
fn curve_tangents_routed_matches_serial() {
    let c = curve(9, false);
    let params = curve_params(&c, BATCH);
    let _lock = counter_lock().lock().unwrap();
    let before = routed_batch_count();
    let mut routed = vec![Vector3::default(); params.len()];
    CurveEvaluator::tangents(&c, &params, &mut routed).unwrap();
    assert_eq!(routed_batch_count(), before + 1, "batch must route");
    let mut serial = Vec::with_capacity(params.len());
    for chunk in params.chunks(ORACLE) {
        let mut buf = vec![Vector3::default(); chunk.len()];
        CurveEvaluator::tangents(&c, chunk, &mut buf).unwrap();
        serial.extend_from_slice(&buf);
    }
    for (i, (a, b)) in routed.iter().zip(&serial).enumerate() {
        assert_vec_eq(a, b, &format!("tangent {i}"));
    }
}

#[test]
fn surface_points_at_routed_matches_serial() {
    for (du, dv, cu, cv, rational) in [(2, 3, 5, 6, false), (9, 2, 12, 4, true)] {
        let s = surface(du, dv, cu, cv, rational);
        let uvs = surface_uvs(&s, BATCH);
        let _lock = counter_lock().lock().unwrap();
        let before = routed_batch_count();
        let mut routed = vec![Point3::default(); uvs.len()];
        SurfaceEvaluator::points_at(&s, &uvs, &mut routed).unwrap();
        assert_eq!(routed_batch_count(), before + 1, "batch must route");
        let mut serial = Vec::with_capacity(uvs.len());
        for chunk in uvs.chunks(ORACLE) {
            let mut buf = vec![Point3::default(); chunk.len()];
            SurfaceEvaluator::points_at(&s, chunk, &mut buf).unwrap();
            serial.extend_from_slice(&buf);
        }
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
    // everything after untouched — and returns the same error. The routing counter proves the
    // compute branch was not taken.
    let c = curve(2, false);
    let mut params = curve_params(&c, BATCH);
    let bad = ROUTED_MIN / 2;
    params[bad] = f64::NAN;
    let _lock = counter_lock().lock().unwrap();
    let before = routed_batch_count();
    let mut got = vec![Point3::default(); params.len()];
    let err = CurveEvaluator::points_at(&c, &params, &mut got).unwrap_err();
    assert_eq!(err, EvalError::NonFinite);
    assert_eq!(routed_batch_count(), before, "fallback must not route");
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

#[test]
fn surface_derivative_batches_routed_match_serial() {
    // Degree 2 in u with order 3 exercises orders above the degree (zero derivative rows);
    // degree 9 the large basis-buffer tier.
    for (du, dv, cu, cv, rational) in [(2, 3, 5, 6, false), (9, 2, 12, 4, true)] {
        let s = surface(du, dv, cu, cv, rational);
        let uvs = surface_uvs(&s, BATCH);
        let _lock = counter_lock().lock().unwrap();
        let before = routed_batch_count();
        let mut du_r = vec![Vector3::default(); uvs.len()];
        let mut dv_r = vec![Vector3::default(); uvs.len()];
        SurfaceEvaluator::first_derivatives(&s, &uvs, &mut du_r, &mut dv_r).unwrap();
        let mut duu_r = vec![Vector3::default(); uvs.len()];
        let mut duv_r = vec![Vector3::default(); uvs.len()];
        let mut dvv_r = vec![Vector3::default(); uvs.len()];
        SurfaceEvaluator::second_derivatives(&s, &uvs, &mut duu_r, &mut duv_r, &mut dvv_r).unwrap();
        let mut duuu_r = vec![Vector3::default(); uvs.len()];
        let mut dvvv_r = vec![Vector3::default(); uvs.len()];
        SurfaceEvaluator::third_derivatives(&s, &uvs, &mut duuu_r, &mut dvvv_r).unwrap();
        assert_eq!(routed_batch_count(), before + 3, "batches must route");
        // Serial oracle covering every element: the same calls in sub-threshold chunks.
        let mut du_s = Vec::with_capacity(uvs.len());
        let mut dv_s = Vec::with_capacity(uvs.len());
        let mut duu_s = Vec::with_capacity(uvs.len());
        let mut duv_s = Vec::with_capacity(uvs.len());
        let mut dvv_s = Vec::with_capacity(uvs.len());
        let mut duuu_s = Vec::with_capacity(uvs.len());
        let mut dvvv_s = Vec::with_capacity(uvs.len());
        for chunk in uvs.chunks(ORACLE) {
            let mut a = vec![Vector3::default(); chunk.len()];
            let mut b = vec![Vector3::default(); chunk.len()];
            SurfaceEvaluator::first_derivatives(&s, chunk, &mut a, &mut b).unwrap();
            du_s.extend_from_slice(&a);
            dv_s.extend_from_slice(&b);
            let mut a = vec![Vector3::default(); chunk.len()];
            let mut b = vec![Vector3::default(); chunk.len()];
            let mut c = vec![Vector3::default(); chunk.len()];
            SurfaceEvaluator::second_derivatives(&s, chunk, &mut a, &mut b, &mut c).unwrap();
            duu_s.extend_from_slice(&a);
            duv_s.extend_from_slice(&b);
            dvv_s.extend_from_slice(&c);
            let mut a = vec![Vector3::default(); chunk.len()];
            let mut b = vec![Vector3::default(); chunk.len()];
            SurfaceEvaluator::third_derivatives(&s, chunk, &mut a, &mut b).unwrap();
            duuu_s.extend_from_slice(&a);
            dvvv_s.extend_from_slice(&b);
        }
        let ctx =
            |what: &str, i: usize| format!("surface ({du}, {dv}) rational {rational}, {what}, {i}");
        for (i, (a, b)) in du_r.iter().zip(&du_s).enumerate() {
            assert_vec_eq(a, b, &ctx("first du", i));
        }
        for (i, (a, b)) in dv_r.iter().zip(&dv_s).enumerate() {
            assert_vec_eq(a, b, &ctx("first dv", i));
        }
        for (i, (a, b)) in duu_r.iter().zip(&duu_s).enumerate() {
            assert_vec_eq(a, b, &ctx("second duu", i));
        }
        for (i, (a, b)) in duv_r.iter().zip(&duv_s).enumerate() {
            assert_vec_eq(a, b, &ctx("second duv", i));
        }
        for (i, (a, b)) in dvv_r.iter().zip(&dvv_s).enumerate() {
            assert_vec_eq(a, b, &ctx("second dvv", i));
        }
        for (i, (a, b)) in duuu_r.iter().zip(&duuu_s).enumerate() {
            assert_vec_eq(a, b, &ctx("third duuu", i));
        }
        for (i, (a, b)) in dvvv_r.iter().zip(&dvvv_s).enumerate() {
            assert_vec_eq(a, b, &ctx("third dvvv", i));
        }
    }
}

#[test]
fn surface_batches_check_lengths_and_stop_at_first_bad_uv() {
    let s = surface(2, 2, 3, 3, true);
    let uvs = surface_uvs(&s, 8);
    // Output-length checks run before anything else, for every output.
    let mut du = vec![Vector3::default(); 8];
    let mut dv = vec![Vector3::default(); 7];
    let err = SurfaceEvaluator::first_derivatives(&s, &uvs, &mut du, &mut dv).unwrap_err();
    assert_eq!(
        err,
        EvalError::LengthMismatch {
            expected: 8,
            actual: 7
        }
    );
    let mut duu = vec![Vector3::default(); 8];
    let mut duv = vec![Vector3::default(); 8];
    let mut dvv = vec![Vector3::default(); 7];
    let err =
        SurfaceEvaluator::second_derivatives(&s, &uvs, &mut duu, &mut duv, &mut dvv).unwrap_err();
    assert_eq!(
        err,
        EvalError::LengthMismatch {
            expected: 8,
            actual: 7
        }
    );
    let mut duuu = vec![Vector3::default(); 8];
    let mut dvvv = vec![Vector3::default(); 7];
    let err = SurfaceEvaluator::third_derivatives(&s, &uvs, &mut duuu, &mut dvvv).unwrap_err();
    assert_eq!(
        err,
        EvalError::LengthMismatch {
            expected: 8,
            actual: 7
        }
    );
    // A batch-sized input with a bad pair mid-way: the routed branch refuses the batch, the
    // serial loop writes up to the bad element and nothing after.
    let mut big = surface_uvs(&s, BATCH);
    let bad = ROUTED_MIN / 2;
    big[bad] = Point2::new(f64::NAN, 0.5);
    let _lock = counter_lock().lock().unwrap();
    let before = routed_batch_count();
    let mut got_du = vec![Vector3::default(); big.len()];
    let mut got_dv = vec![Vector3::default(); big.len()];
    let err = SurfaceEvaluator::first_derivatives(&s, &big, &mut got_du, &mut got_dv).unwrap_err();
    assert_eq!(err, EvalError::NonFinite);
    assert_eq!(routed_batch_count(), before, "fallback must not route");
    // Oracle: the same call one element shorter stays below the threshold and runs serially.
    let mut want_du = vec![Vector3::default(); bad + 1];
    let mut want_dv = vec![Vector3::default(); bad + 1];
    let serial_err =
        SurfaceEvaluator::first_derivatives(&s, &big[..bad + 1], &mut want_du, &mut want_dv)
            .unwrap_err();
    assert_eq!(err, serial_err);
    for i in 0..bad {
        assert_vec_eq(&got_du[i], &want_du[i], &format!("partial du {i}"));
        assert_vec_eq(&got_dv[i], &want_dv[i], &format!("partial dv {i}"));
    }
    assert_eq!(got_du[bad], Vector3::default());
    assert_eq!(got_dv[bad], Vector3::default());
    assert_eq!(got_du[big.len() - 1], Vector3::default());
}

#[test]
fn projectively_transformed_surface_routed_matches_serial() {
    // A projective transform can store finite homogeneous coordinates whose Cartesian
    // dehomogenization overflows. The routed path must blend the stored homogeneous values —
    // exactly what the scalar path does — instead of rebuilding them from the Cartesian
    // control points, where an overflowed coordinate turns a finite evaluation into an
    // infinity (and a zero basis weight on it into NaN).
    // Control points stay in [0, 0.9] x [0, 0.75] x [0, 0.75] with weights up to 1.5, so the
    // transform keeps every homogeneous coordinate finite (<= 1.35e308) while the Cartesian
    // dehomogenization of the x = 0.9 column overflows (2e308 x).
    let cu = 4;
    let cv = 4;
    let pts: Vec<Point3> = (0..cu * cv)
        .map(|idx| {
            let (i, j) = (idx / cv, idx % cv);
            Point3::new(i as f64 * 0.3, j as f64 * 0.25, ((i * j) % 4) as f64 * 0.25)
        })
        .collect();
    let weights: Vec<f64> = (0..cu * cv)
        .map(|idx| 0.5 + ((idx * 3) % 5) as f64 * 0.25)
        .collect();
    let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
    let mut s = NurbsSurface::create(
        2,
        2,
        cu,
        cv,
        &pts,
        &knots,
        &knots,
        &weights,
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let m = Matrix4::from_rows([
        [1.0e308, 0.0, 0.0, 0.0],
        [0.0, 1.0e308, 0.0, 0.0],
        [0.0, 0.0, 1.0e308, 0.0],
        [0.0, 0.0, 0.0, 0.5],
    ]);
    s.transform_by(&m).unwrap();
    // The scenario: stored Cartesian control points overflow while the stored homogeneous
    // values stay finite.
    assert!(
        s.control_points()
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
    );
    let uvs = surface_uvs(&s, BATCH);
    let _lock = counter_lock().lock().unwrap();
    let before = routed_batch_count();
    let mut routed = vec![Point3::default(); uvs.len()];
    SurfaceEvaluator::points_at(&s, &uvs, &mut routed).unwrap();
    assert_eq!(routed_batch_count(), before + 1, "batch must route");
    // Scalar oracle per element (each call stays below the threshold and runs serially).
    let mut finite = 0;
    for (i, &uv) in uvs.iter().enumerate() {
        let want = s.point_at(uv).unwrap();
        assert_pt_eq(&routed[i], &want, &format!("projective surface {i}"));
        if want.x.is_finite() && want.y.is_finite() && want.z.is_finite() {
            finite += 1;
        }
    }
    assert!(
        finite > 0,
        "the scenario must include finite scalar evaluations"
    );
}

#[test]
fn stationary_tangent_routed_batch_stops_at_the_degenerate_element() {
    // Quadratic non-rational curve with P0 = P2: the first derivative vanishes exactly at
    // t = 0.5 (the curve doubles back on itself). The routed batch recomputes each degenerate
    // candidate with the scalar kernel before classifying it; here the scalar kernel agrees,
    // so the call fails with Degenerate and the writes stop exactly at the degenerate element
    // — the sentinel shows where.
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let pts = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 0.0),
    ];
    let c = NurbsCurve3::create_non_rational(&pts, 2, &knots, false).unwrap();
    let params: Vec<f64> = (0..=BATCH).map(|i| i as f64 / BATCH as f64).collect();
    assert_eq!(params[ROUTED_MIN], 0.5);
    let sentinel = Vector3::new(-1.0e300, -1.0e300, -1.0e300);
    let mut out = vec![sentinel; params.len()];
    let _lock = counter_lock().lock().unwrap();
    let before = routed_batch_count();
    let err = CurveEvaluator::tangents(&c, &params, &mut out).unwrap_err();
    assert_eq!(err, EvalError::Degenerate);
    // The routed batch ran (and was counted) before the write loop reached the bad element.
    assert_eq!(routed_batch_count(), before + 1);
    // Every element before the degenerate one is written with the serial tangent, bit for
    // bit; the degenerate element and everything after keep the sentinel.
    for i in 0..ROUTED_MIN {
        let mut want = [Vector3::default()];
        CurveEvaluator::tangents(&c, &params[i..i + 1], &mut want).unwrap();
        assert_vec_eq(&out[i], &want[0], &format!("tangent {i}"));
    }
    for (i, p) in out.iter().enumerate().skip(ROUTED_MIN) {
        assert_eq!(
            (p.x.to_bits(), p.y.to_bits(), p.z.to_bits()),
            (
                sentinel.x.to_bits(),
                sentinel.y.to_bits(),
                sentinel.z.to_bits()
            ),
            "element {i} must stay untouched"
        );
    }
}
