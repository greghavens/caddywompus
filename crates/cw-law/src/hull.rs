//! The kernel's test that a spline's control polygon neither folds back on itself nor comes
//! near itself away from its neighbouring legs.

#![allow(clippy::neg_cmp_op_on_partial_ord)]

use cw_geom::kernel::cvec::RESNOR;
use cw_geom::kernel::spline_curve::Bs3;

/// The value the leg distance gives for legs that stay apart.
const APART: f64 = 99.0;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Whether two points are within `tol` of each other, by the kernel's box test and then its
/// distance test.
fn coincident(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let dx = b[0] - a[0];
    if !(dx <= tol && -tol <= dx) {
        return false;
    }
    let dy = b[1] - a[1];
    if !(dy <= tol && -tol <= dy) {
        return false;
    }
    let dz = b[2] - a[2];
    if !(dz <= tol && -tol <= dz) {
        return false;
    }
    (dy * dy + dx * dx) + dz * dz <= tol * tol
}

/// Drops each control point that coincides with the one kept before it; returns how many
/// remain at the front of `points`.
fn drop_repeats(points: &mut [[f64; 3]], tol: f64) -> usize {
    let mut n = points.len();
    let mut k = 1;
    while k < n {
        if coincident(points[k - 1], points[k], tol) {
            n -= 1;
            points.copy_within(k + 1..n + 1, k);
        } else {
            k += 1;
        }
    }
    n
}

/// Whether leg `b` turns back along leg `a`: the legs point against each other and lie within
/// `tol` (relative to their lengths) of one line.
fn folds_back(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let dot = (b[0] * a[0] + b[1] * a[1]) + b[2] * a[2];
    let aa = (a[0] * a[0] + a[1] * a[1]) + a[2] * a[2];
    let bb = (b[0] * b[0] + b[1] * b[1]) + b[2] * b[2];
    if dot > 0.0 || (aa * 0.999) * bb > dot * dot {
        return false;
    }
    let c1 = a[2] * b[0] - b[2] * a[0];
    let c2 = b[2] * a[1] - a[2] * b[1];
    let c3 = a[0] * b[1] - b[0] * a[1];
    ((tol * tol) * aa) * bb >= (c1 * c1 + c2 * c2) + c3 * c3
}

/// The kernel's distance between leg `p0 p1` and leg `q0 q1`: below 1 when they come within
/// `tol` of each other, [`APART`] when they cannot.
fn leg_distance(p0: [f64; 3], p1: [f64; 3], q0: [f64; 3], q1: [f64; 3], tol: f64) -> f64 {
    for i in 0..3 {
        let qmin = if q1[i] > q0[i] { q0[i] } else { q1[i] };
        let pmax = if p0[i] > p1[i] { p0[i] } else { p1[i] };
        if qmin > tol + pmax {
            return APART;
        }
        let qmax = if q0[i] > q1[i] { q0[i] } else { q1[i] };
        let pmin = if p1[i] > p0[i] { p0[i] } else { p1[i] };
        if pmin - tol > qmax {
            return APART;
        }
    }
    let u = sub(q1, q0);
    let v = sub(p1, p0);
    let w = sub(p0, q0);
    let vv = (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2];
    let uv = (u[1] * v[1] + u[0] * v[0]) + u[2] * v[2];
    let uu = (u[1] * u[1] + u[0] * u[0]) + u[2] * u[2];
    let vw = (v[1] * w[1] + v[0] * w[0]) + v[2] * w[2];
    let uw = (u[1] * w[1] + u[0] * w[0]) + u[2] * w[2];
    let den = uu * vv - uv * uv;
    if den <= 1e-11 {
        if 0.0 >= uu || 0.0 >= vv {
            return APART;
        }
        let a = u[0] * w[2] - u[2] * w[0];
        let b = u[2] * w[1] - u[1] * w[2];
        let c = u[1] * w[0] - u[0] * w[1];
        if (((a * a + b * b) + c * c) / uu).abs() > tol * tol {
            return APART;
        }
        let e = sub(q1, p0);
        let s0 = -vw / vv;
        let s1 = ((e[1] * v[1] + e[0] * v[0]) + e[2] * v[2]) / vv;
        let r = tol / vv.sqrt();
        if -r > s0 && -r > s1 {
            return APART;
        }
        if s0 > r + 1.0 && s1 > r + 1.0 {
            return APART;
        }
        let m = if s1 > s0 { s0 } else { s1 };
        let d = m - r;
        return if 0.0 > d { 0.0 } else { d };
    }
    let clamp = |x: f64| {
        if 0.0 > x {
            0.0
        } else if x > 1.0 {
            1.0
        } else {
            x
        }
    };
    let s = clamp((uw * uv - vw * uu) / den);
    let t = clamp((uw * vv - vw * uv) / den);
    let dx = (v[0] * s + p0[0]) - (u[0] * t + q0[0]);
    let dy = (v[1] * s + p0[1]) - (u[1] * t + q0[1]);
    let dz = (v[2] * s + p0[2]) - (u[2] * t + q0[2]);
    if (dy * dy + dx * dx) + dz * dz > tol * tol {
        return APART;
    }
    let x = s - (vv / den).sqrt() * tol;
    if 0.0 > x {
        0.0
    } else {
        x
    }
}

/// The kernel's hull test of `spline` to `tol`, with no clash list asked for: false when a leg
/// of the control polygon turns back along the one before it, or comes within `tol` of a leg
/// that is not its neighbour.
pub(crate) fn check_hull(spline: &Bs3, closed: bool, tol: f64) -> bool {
    let mut points = spline.points.clone();
    let m = drop_repeats(&mut points, tol) as i64;
    let mut last = if closed { m - 2 } else { m - 1 };
    let mut i: i64 = 0;
    while i < m - 2 {
        let (iu, ju, ku) = (i as usize, i as usize + 1, i as usize + 2);
        let a = sub(points[ju], points[iu]);
        let b = sub(points[ku], points[ju]);
        if folds_back(a, b, RESNOR) {
            return false;
        }
        let mut j = i + 2;
        while j < last {
            let jj = j as usize;
            if leg_distance(points[iu], points[ju], points[jj], points[jj + 1], tol) < 1.0 {
                return false;
            }
            j += 1;
        }
        last = m - 1;
        i += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spline(points: Vec<[f64; 3]>) -> Bs3 {
        let n = points.len();
        let mut knots = vec![0.0; 4];
        for k in 1..n - 3 {
            knots.push(k as f64);
        }
        knots.extend([(n - 3) as f64; 4]);
        Bs3 {
            degree: 3,
            knots,
            points,
            weights: None,
        }
    }

    #[test]
    fn a_straight_polygon_passes() {
        let s = spline((0..6).map(|k| [k as f64, 0.0, 0.0]).collect());
        assert!(check_hull(&s, false, 1e-6));
    }

    #[test]
    fn a_polygon_turning_back_fails() {
        let s = spline(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ]);
        assert!(!check_hull(&s, false, 1e-6));
    }

    #[test]
    fn a_polygon_crossing_itself_fails() {
        let s = spline(vec![
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [1.0, -1.0, 0.0],
        ]);
        assert!(!check_hull(&s, false, 1e-6));
    }

    #[test]
    fn repeated_points_are_dropped_first() {
        let mut p = vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        assert_eq!(drop_repeats(&mut p, 1e-6), 2);
        assert_eq!(p[1], [1.0, 0.0, 0.0]);
    }

    #[test]
    fn a_square_closing_on_itself_passes_when_closed() {
        let s = spline(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0],
        ]);
        assert!(check_hull(&s, true, 1e-6));
    }
}
