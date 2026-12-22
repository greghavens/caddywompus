//! Exact NURBS forms of the analytic curves (Fusion's `asNurbsCurve`).

use cw_math::Interval;
use cw_nurbs::{ControlPoint, NurbsCurve};

use crate::conic::Conic;
use crate::conventions::conic_nurbs_segments;
use crate::error::GeomError;

/// The rational quadratic NURBS form of the conic `c + cos t·a + sin t·b` over `range` (the
/// curve's own parameter range), running from the curve's start to its end.
///
/// The sweep is cut into [`conic_nurbs_segments`] equal Bézier segments (one per started
/// quarter turn up to three, four beyond, also above a full turn), with the standard control
/// points and middle weights `cos(Δ/2)`. The knots are the curve parameters: the start and end
/// tripled, every joint doubled.
///
/// # Errors
/// [`GeomError::Nurbs`] when the segments cannot form a valid curve (a segment of a half turn
/// or more, from a sweep of two full turns or more).
pub(crate) fn conic_nurbs<P: ControlPoint>(
    k: &Conic<P>,
    range: Interval,
) -> Result<NurbsCurve<P>, GeomError> {
    let (start, end) = (range.start, range.end);
    let segments = conic_nurbs_segments(end - start);
    let delta = (end - start) / segments as f64;
    let w = (0.5 * delta).cos();
    let at = |t: f64| {
        let (s, c) = t.sin_cos();
        k.center + k.a * c + k.b * s
    };
    let mut points = Vec::with_capacity(2 * segments + 1);
    let mut weights = Vec::with_capacity(2 * segments + 1);
    let mut knots = vec![start; 3];
    points.push(at(start));
    weights.push(1.0);
    for i in 0..segments {
        let t0 = start + delta * i as f64;
        let t1 = if i + 1 == segments { end } else { t0 + delta };
        let (s, c) = (0.5 * (t0 + t1)).sin_cos();
        points.push(k.center + (k.a * c + k.b * s) * (1.0 / w));
        weights.push(w);
        points.push(at(t1));
        weights.push(1.0);
        if i + 1 < segments {
            knots.extend_from_slice(&[t1, t1]);
        }
    }
    knots.extend_from_slice(&[end; 3]);
    Ok(NurbsCurve::create_rational(
        &points, 2, &knots, &weights, false,
    )?)
}

/// The degree-1 NURBS form of the segment from `start` to `end` (Fusion's `asNurbsCurve`):
/// degree 1, knots `[0, 0, L, L]` with `L` the segment length, so the NURBS curve runs over
/// `[0, L]` while the segment itself runs over `[0, 1]` (so (0, 0)→(1, 1) gives the knots
/// `[0, 0, √2, √2]`).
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
