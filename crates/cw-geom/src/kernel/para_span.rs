//! The kernel's spans of spline curves: where such a span is halved.
//!
//! The comparisons keep the kernel's operand order, and with it its outcome for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::cvec::{RESABS, RESNOR};
use super::interval::Interval;

/// A discontinuity counts only this many angular resolutions inside the span.
const DISCONTINUITY_MARGIN: f64 = 95000.0;
/// A split point within this many absolute resolutions of a span end is degenerate.
const DEGENERATE_FACTOR: f64 = 1.05;

/// Whether `p` lies within `e` of `q`: each coordinate, then `(dy² + dx²) + dz² ≤ e²`.
pub(crate) fn coincident(p: [f64; 3], q: [f64; 3], e: f64) -> bool {
    let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    for c in d {
        if !(c <= e) || !(-e <= c) {
            return false;
        }
    }
    e * e >= (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]
}

/// Where the kernel halves a spline span from `lo` to `hi` (parameters and points) with
/// middle parameter `mid`.
///
/// 1. The discontinuity nearest the middle that lies more than `95000` angular resolutions
///    inside the span (`discs` in parameter order; ties keep the first).
/// 2. That is dropped for the middle when the curve point there is within `1.05` absolute
///    resolutions of either end point.
/// 3. Still at the middle and the span covering more than one knot interval (`spans`, in
///    order): the knot of the interval holding the middle (within the absolute resolution) —
///    its upper end for the first interval, its lower end for the last, otherwise the lower
///    end when the interval's middle is above `mid` and the upper end when not. A knot not
///    strictly inside the span gives the middle back.
/// 4. A knot point within `1.05` absolute resolutions of an end point falls back to the
///    choice of steps 1 and 2.
pub(crate) fn split_parameter(
    lo: (f64, [f64; 3]),
    hi: (f64, [f64; 3]),
    mid: f64,
    discs: &[f64],
    spans: &[Interval],
    point_at: impl Fn(f64) -> [f64; 3],
) -> f64 {
    let margin = RESNOR * DISCONTINUITY_MARGIN;
    let mut s = mid;
    let mut best = hi.0 - lo.0;
    for &d in discs {
        if !(d > lo.0 + margin) {
            continue;
        }
        if !(hi.0 - margin > d) {
            break;
        }
        let dist = (mid - d).abs();
        if !(best <= dist) {
            s = d;
            best = dist;
        }
    }
    let e = RESABS * DEGENERATE_FACTOR;
    let degenerate = |t: f64| {
        let p = point_at(t);
        coincident(p, lo.1, e) || coincident(p, hi.1, e)
    };
    if degenerate(s) {
        s = mid;
    }
    let kept = s;
    if s == mid && spans.len() > 1 {
        let n = spans.len();
        for (i, iv) in spans.iter().enumerate() {
            if !iv.contains(kept, RESABS) {
                continue;
            }
            s = if i == 0 {
                iv.hi
            } else if i + 1 == n {
                iv.lo
            } else if iv.mid_pt() <= mid {
                iv.hi
            } else {
                iv.lo
            };
            break;
        }
        if lo.0 >= s || !(s < hi.0) {
            s = kept;
        }
    }
    if degenerate(s) { kept } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(t: f64) -> [f64; 3] {
        [t, 0.0, 0.0]
    }

    #[test]
    fn prefers_discontinuities_then_knots() {
        let lo = (0.0, [0.0; 3]);
        let hi = (4.0, [4.0, 0.0, 0.0]);
        assert_eq!(
            split_parameter(lo, hi, 2.0, &[0.5, 2.5, 3.0], &[], line),
            2.5
        );
        assert_eq!(split_parameter(lo, hi, 2.0, &[1e-6], &[], line), 2.0);
        let spans = [
            Interval::new(0.0, 1.0),
            Interval::new(1.0, 3.5),
            Interval::new(3.5, 4.0),
        ];
        assert_eq!(split_parameter(lo, hi, 2.0, &[], &spans, line), 1.0);
        let two = [Interval::new(0.0, 1.5), Interval::new(1.5, 4.0)];
        assert_eq!(split_parameter(lo, hi, 2.0, &[], &two, line), 1.5);
    }
}
