//! The kernel's test for a discontinuity between the derivatives on either side of a point.
//!
//! The comparisons keep the kernel's operand order, and with it its outcome for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use cw_math::Point3;
use cw_nurbs::NurbsCurve;

use super::cvec::{RESABS, RESNOR, is_zero};
use super::spline_curve::evaluate_sided;

/// The kernel's knot tolerance.
const KNOT_TOLERANCE: f64 = 1e-10;
/// The most derivatives the kernel compares at a knot.
const COMPARED_DERIVATIVES: usize = 3;

/// The default tolerances are this many angular resolutions.
const TOLERANCE_FACTOR: f64 = 100.0;

/// Whether `d` lies outside `tol`: a component beyond it, or `|d|² > tol²`, summed as
/// `(first² + second²) + third²` in the order given.
fn outside(d: [f64; 3], tol: f64) -> bool {
    for c in d {
        if !(c <= tol) || !(-tol <= c) {
            return true;
        }
    }
    !(d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= tol * tol)
}

/// The order of the discontinuity between the derivatives `below` and `above` (first,
/// second, third, as many as `n` says), compared to `tols` (the default is `1e-8` for each
/// order): `0` for none, `1` where the tangent direction jumps, `2` where the curvature
/// vector does, `3` where its rate of change does.
///
/// When both first derivatives vanish (within the absolute resolution) the test moves one
/// derivative up and counts one order more; when only one does, the order is `1`.
pub(crate) fn test_discontinuity(
    below: &[[f64; 3]],
    above: &[[f64; 3]],
    n: usize,
    tols: Option<[f64; 3]>,
) -> u32 {
    if n < 1 {
        return 0;
    }
    let tol = tols.unwrap_or([
        RESNOR * TOLERANCE_FACTOR,
        RESNOR * TOLERANCE_FACTOR,
        RESNOR * TOLERANCE_FACTOR,
    ]);
    let zb = is_zero(below[0], RESABS);
    let za = is_zero(above[0], RESABS);
    if zb != za {
        return 1;
    }
    if zb && za {
        let r = test_discontinuity(&below[1..], &above[1..], n - 1, Some([tol[1], tol[2], 0.0]));
        return if r > 0 { r + 1 } else { r };
    }
    let [bx, by, bz] = below[0];
    let [ax, ay, az] = above[0];
    let c1 = az * by - ay * bz;
    let c2 = ax * bz - bx * az;
    let c3 = bx * ay - ax * by;
    let cross = (c2 * c2 + c1 * c1) + c3 * c3;
    let b2 = (bx * bx + by * by) + bz * bz;
    let a2 = (ax * ax + ay * ay) + az * az;
    if cross > tol[0] * tol[0] * b2 * a2 {
        return 1;
    }
    if 0.0 > (bx * ax + ay * by) + bz * az {
        return 1;
    }
    if n < 2 {
        return 0;
    }
    let [b2x, b2y, b2z] = below[1];
    let [a2x, a2y, a2z] = above[1];
    let b2sq = b2 * b2;
    let a2sq = a2 * a2;
    let mb = -((b2x * bx + b2y * by) + b2z * bz) / b2sq;
    let ma = -((a2x * ax + a2y * ay) + a2z * az) / a2sq;
    let kb = [mb * bx + b2x / b2, mb * by + b2y / b2, mb * bz + b2z / b2];
    let ka = [ma * ax + a2x / a2, ma * ay + a2y / a2, ma * az + a2z / a2];
    if outside([kb[0] - ka[0], kb[1] - ka[1], kb[2] - ka[2]], tol[1]) {
        return 2;
    }
    if n < 3 {
        return 0;
    }
    let [b3x, b3y, b3z] = below[2];
    let [a3x, a3y, a3z] = above[2];
    let ib = 1.0 / b2.sqrt();
    let ia = 1.0 / a2.sqrt();
    let qb = ((mb * 4.0) * mb) / ib
        - (((b2x * b2x + b2y * b2y) + b2z * b2z) + ((b3x * bx + b3y * by) + b3z * bz)) * ib / b2sq;
    let qa = ((ma * 4.0) * ma) / ia
        - (((a3x * ax + a3y * ay) + a3z * az) + ((a2x * a2x + a2y * a2y) + a2z * a2z)) * ia / a2sq;
    let (mbd, mad) = (mb * 3.0, ma * 3.0);
    let jb = [
        (b3x / b2 + mbd * b2x) * ib + bx * qb,
        (b3y / b2 + mbd * b2y) * ib + by * qb,
        (b3z / b2 + mbd * b2z) * ib + bz * qb,
    ];
    let ja = [
        (a3x / a2 + mad * a2x) * ia + ax * qa,
        (a3y / a2 + mad * a2y) * ia + ay * qa,
        (a3z / a2 + mad * a2z) * ia + az * qa,
    ];
    let d = [jb[0] - ja[0], jb[1] - ja[1], jb[2] - ja[2]];
    for c in d {
        if !(c <= tol[2]) || !(-tol[2] <= c) {
            return 3;
        }
    }
    if tol[2] * tol[2] >= (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] {
        0
    } else {
        3
    }
}

/// The discontinuities the kernel records for a non-periodic spline curve, in parameter
/// order, each with its order.
///
/// Each interior knot (runs of knots within `1e-10` of each other count once, at their
/// last value) is tested by [`test_discontinuity`] on the first three derivatives looked at
/// from below and from above. Where that finds a discontinuity, its order is raised to
/// `p − (m − 1)` if that is higher (`m` the knot's multiplicity). `None` for a periodic
/// curve.
pub(crate) fn spline_discontinuities(c: &NurbsCurve<Point3>) -> Option<Vec<(f64, u32)>> {
    if c.is_periodic() {
        return None;
    }
    let p = c.degree();
    let u = c.knots();
    let n = u.len();
    let mut out = Vec::new();
    let mut extra = 0usize;
    let mut i = p + 1;
    while i + p + 1 < n {
        let k = u[i];
        i += 1;
        if KNOT_TOLERANCE >= (k - u[i]).abs() {
            extra += 1;
            continue;
        }
        let below = evaluate_sided(c, k, COMPARED_DERIVATIVES, -1)?;
        let above = evaluate_sided(c, k, COMPARED_DERIVATIVES, 1)?;
        let ord = test_discontinuity(&below[1..], &above[1..], COMPARED_DERIVATIVES, None);
        if ord > 0 {
            let floor = p as i64 - extra as i64;
            let ord = if (ord as i64) < floor {
                floor as u32
            } else {
                ord
            };
            out.push((k, ord));
        }
        extra = 0;
    }
    Some(out)
}

/// The parameters of the discontinuities of order `order` or lower, in parameter order, as
/// the kernel's curve reports them for a span to split at.
pub(crate) fn discontinuities_up_to(discs: &[(f64, u32)], order: u32) -> Vec<f64> {
    let mut t: Vec<f64> = discs
        .iter()
        .filter(|&&(_, o)| o <= order)
        .map(|&(t, _)| t)
        .collect();
    t.sort_by(f64::total_cmp);
    t
}

/// The order of the discontinuity the kernel's curve reports at `t`
/// (`discontinuity_info::discontinuous_at` with the knot tolerance): the lowest order among
/// the discontinuities strictly within `1e-10` of `t`, `0` where there is none.
pub(crate) fn discontinuous_at(discs: &[(f64, u32)], t: f64) -> u32 {
    let (lo, hi) = (t - KNOT_TOLERANCE, KNOT_TOLERANCE + t);
    discs
        .iter()
        .filter(|&&(d, _)| d > lo && hi > d)
        .map(|&(_, o)| o)
        .min()
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn order_at_a_parameter() {
        let discs = [(1.0, 2), (1.0 + 5e-11, 1), (2.0, 3)];
        assert_eq!(discontinuous_at(&discs, 1.0), 1);
        assert_eq!(discontinuous_at(&discs, 2.0 + 2e-10), 0);
        assert_eq!(discontinuous_at(&discs, 2.0), 3);
        assert_eq!(discontinuous_at(&discs, f64::NAN), 0);
    }

    #[test]
    fn orders() {
        let s = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert_eq!(test_discontinuity(&s, &s, 3, None), 0);
        let kink = [[0.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert_eq!(test_discontinuity(&s, &kink, 3, None), 1);
        let bend = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 1.0]];
        assert_eq!(test_discontinuity(&s, &bend, 3, None), 2);
        assert_eq!(test_discontinuity(&s, &bend, 1, None), 0);
        let twist = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 2.0]];
        assert_eq!(test_discontinuity(&s, &twist, 3, None), 3);
        let flat = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        assert_eq!(test_discontinuity(&flat, &flat, 3, None), 0);
        assert_eq!(test_discontinuity(&flat, &s, 3, None), 1);
    }

    #[test]
    fn spline_knots() {
        let pts: Vec<Point3> = [
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 1.0, 0.0],
            [4.0, 0.0, 0.0],
            [5.0, 2.0, 0.0],
        ]
        .iter()
        .map(|p| Point3::new(p[0], p[1], p[2]))
        .collect();
        let smooth = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        let c = NurbsCurve::create_non_rational(&pts, 3, &smooth, false).unwrap();
        let d = spline_discontinuities(&c).unwrap();
        assert!(d.iter().all(|&(_, o)| o == 3), "{d:?}");
        let kinked = [0.0, 0.0, 0.0, 0.0, 1.5, 1.5, 1.5, 3.0, 3.0, 3.0, 3.0];
        let pts7: Vec<Point3> = pts
            .iter()
            .copied()
            .chain([Point3::new(6.0, 0.0, 0.0)])
            .collect();
        let k = NurbsCurve::create_non_rational(&pts7, 3, &kinked, false).unwrap();
        assert_eq!(spline_discontinuities(&k).unwrap(), vec![(1.5, 1)]);
        assert_eq!(
            discontinuities_up_to(&[(2.0, 3), (1.0, 2), (0.5, 1)], 2),
            vec![0.5, 1.0]
        );
    }
}
