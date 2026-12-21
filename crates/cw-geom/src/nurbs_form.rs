//! Exact NURBS forms of the analytic curves (Fusion's `asNurbsCurve`).

use cw_math::Interval;
use cw_nurbs::{ControlPoint, NurbsCurve, convert};

use crate::conic::Conic;
use crate::conventions::{CONIC_NURBS_IS_PERIODIC, conic_nurbs_knot_range};
use crate::error::GeomError;

/// The rational quadratic NURBS form of the conic `c + cos t·a + sin t·b` over `range` (the
/// curve's own parameter range, at most one turn), running from the curve's start to its end.
///
/// The control points and weights are the standard ones (one Bézier segment per started
/// quarter turn, middle weights `cos(Δθ/2)`); the knots span
/// [`conic_nurbs_knot_range`] of the curve's range, with the segment joints at the
/// curve parameters of the joints.
pub(crate) fn conic_nurbs<P: ControlPoint>(
    k: &Conic<P>,
    range: Interval,
) -> Result<NurbsCurve<P>, GeomError> {
    let base = convert::elliptical_arc(k.center, k.a, k.b, 1.0, 1.0, range.start, range.end)?;
    let data = base.get_data();
    let (k0, k1) = conic_nurbs_knot_range(range.start, range.end);
    // The base knots run over [0, 1] (or over the angle range); map them affinely, keeping
    // the end values exact.
    let r = base.parameter_range();
    let knots: Vec<f64> = data
        .knots
        .iter()
        .map(|&t| {
            if t == r.start {
                k0
            } else if t == r.end {
                k1
            } else {
                k0 + (k1 - k0) * ((t - r.start) / (r.end - r.start))
            }
        })
        .collect();
    Ok(NurbsCurve::create_rational(
        &data.control_points,
        data.degree,
        &knots,
        &data.weights,
        CONIC_NURBS_IS_PERIODIC && range.length() >= std::f64::consts::TAU,
    )?)
}

/// The degree-1 NURBS form of the segment from `start` to `end` (Fusion's `asNurbsCurve`):
/// knots `[0, 0, L, L]` with `L` the segment length, so the NURBS curve runs over `[0, L]`
/// while the segment itself runs over `[0, 1]` (Fusion's line→NURBS constructor
/// `AcGeImpNurbCurve3d::AcGeImpNurbCurve3d(AcGeImpLinearEnt3d const&)` measures the segment
/// length into the knots; a genuine Fusion asymmetry, probes give `[0, 0, √2, √2]` for
/// (0, 0)→(1, 1)).
pub(crate) fn segment_nurbs<P: ControlPoint>(start: P, end: P) -> Result<NurbsCurve<P>, GeomError> {
    let a = start.xyz();
    let b = end.xyz();
    let delta = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let length = delta.iter().map(|c| c * c).sum::<f64>().sqrt();
    Ok(NurbsCurve::create_non_rational(
        &[start, end],
        1,
        &[0.0, 0.0, length, length],
        false,
    )?)
}
