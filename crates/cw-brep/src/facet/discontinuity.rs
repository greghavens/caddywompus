//! Spline discontinuities: the parameters where a spline curve loses continuity in its
//! first, second or third derivative, each with its order.
//!
//! Every distinct interior knot is tested. The first three derivatives from either side
//! of it are compared geometrically: a jump in the unit tangent is order 1, in the
//! curvature vector order 2, in the curvature's rate order 3 (each within 100 times the
//! kernel's normal tolerance). A knot found discontinuous takes the larger of that order
//! and `degree − multiplicity + 1`. Knots closer than 1e-10 count as one.

use cw_geom::Curve3D;
use cw_nurbs::NurbsCurve3;

/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;
/// The kernel's normal (angle) tolerance.
const RESNOR: f64 = 1e-10;
/// Knots closer than this are one knot.
const KNOT_TOL: f64 = 1e-10;

/// A discontinuity of a curve: its parameter and order (1 to 3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Discontinuity {
    /// The curve parameter.
    pub parameter: f64,
    /// The lowest derivative order that jumps there.
    pub order: i32,
}

type V = [f64; 3];

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn is_zero(a: V, tol: f64) -> bool {
    a[0].abs() <= tol && a[1].abs() <= tol && a[2].abs() <= tol
}

/// The kernel's discontinuity test on the derivatives `l` and `r` (first, second and
/// third) from the left and the right of a parameter, using the first `n` of them: 0
/// when continuous, else the order of the first derivative that jumps.
fn test(l: &[V], r: &[V], n: usize, tol: &[f64]) -> i32 {
    if n < 1 {
        return 0;
    }
    let zl = is_zero(l[0], RESABS);
    let zr = is_zero(r[0], RESABS);
    if zl != zr {
        return 1;
    }
    if zl {
        let o = test(&l[1..], &r[1..], n - 1, &tol[1..]);
        return if o < 1 { o } else { o + 1 };
    }
    let (a, b) = (l[0], r[0]);
    let cx = b[2] * a[1] - b[1] * a[2];
    let cy = b[0] * a[2] - a[0] * b[2];
    let cz = a[0] * b[1] - b[0] * a[1];
    let x = dot(a, a);
    let y = dot(b, b);
    if !(cy * cy + cx * cx + cz * cz <= tol[0] * tol[0] * x * y && 0.0 <= dot(a, b)) {
        return 1;
    }
    if n < 2 {
        return 0;
    }
    let x2 = x * x;
    let y2 = y * y;
    let ka = -dot(l[1], a) / x2;
    let kb = -dot(r[1], b) / y2;
    let t1 = tol[1];
    let c: Vec<f64> = (0..3)
        .map(|i| (ka * a[i] + l[1][i] / x) - (kb * b[i] + r[1][i] / y))
        .collect();
    if c.iter().any(|&v| t1 < v || v < -t1) || t1 * t1 < c[0] * c[0] + c[1] * c[1] + c[2] * c[2]
    {
        return 2;
    }
    if n < 3 {
        return 0;
    }
    let sl = 1.0 / x.sqrt();
    let sr = 1.0 / y.sqrt();
    let ql = (ka * 4.0 * ka) / sl - ((dot(l[1], l[1]) + dot(l[2], a)) * sl) / x2;
    let qr = (kb * 4.0 * kb) / sr - ((dot(r[2], b) + dot(r[1], r[1])) * sr) / y2;
    let t2 = tol[2];
    let e: Vec<f64> = (0..3)
        .map(|i| {
            ((l[2][i] / x + ka * 3.0 * l[1][i]) * sl + a[i] * ql)
                - ((r[2][i] / y + kb * 3.0 * r[1][i]) * sr + b[i] * qr)
        })
        .collect();
    if e.iter().any(|&v| t2 < v || v < -t2) {
        return 3;
    }
    if t2 * t2 < e[0] * e[0] + e[1] * e[1] + e[2] * e[2] {
        3
    } else {
        0
    }
}


/// The first three derivatives of `c` at `t` from the span on its left (`left`) or the
/// span on its right.
fn derivatives(c: &NurbsCurve3, t: f64, left: bool) -> Option<[V; 3]> {
    let side = if left {
        c.split_at(t).ok()?.0
    } else {
        c.split_at(t).ok()?.1
    };
    let d = side.eval_at(t, 3);
    Some([d[1], d[2], d[3]])
}

/// The discontinuities of a spline curve, in increasing parameter.
fn spline_discontinuities(c: &NurbsCurve3) -> Vec<Discontinuity> {
    let tol = [RESNOR * 100.0, RESNOR * 100.0, RESNOR * 100.0];
    let clamped = if c.is_periodic() {
        c.to_clamped()
    } else {
        c.clone()
    };
    let p = clamped.degree();
    let k = clamped.knots();
    let mut out = Vec::new();
    let mut repeats = 0usize;
    let mut i = p + 1;
    while i + p + 1 < k.len() {
        if KNOT_TOL < (k[i] - k[i + 1]).abs() {
            let t = k[i];
            if let (Some(l), Some(r)) = (
                derivatives(&clamped, t, true),
                derivatives(&clamped, t, false),
            ) {
                let o = test(&l, &r, 3, &tol);
                if 0 < o {
                    let by_knots = p as i32 - repeats as i32;
                    out.push(Discontinuity {
                        parameter: t,
                        order: o.max(by_knots),
                    });
                }
            }
            repeats = 0;
        } else {
            repeats += 1;
        }
        i += 1;
    }
    if c.is_periodic() {
        let range = c.parameter_range();
        let end = c.eval_at(range.end, 3);
        let start = c.eval_at(range.start, 3);
        let o = test(
            &[end[1], end[2], end[3]],
            &[start[1], start[2], start[3]],
            3,
            &tol,
        );
        if 0 < o {
            out.insert(
                0,
                Discontinuity {
                    parameter: range.start,
                    order: o,
                },
            );
        }
    }
    out
}

/// The discontinuities of a curve, in increasing parameter: a spline's (a polyline is the
/// degree-1 spline through its points); none for lines, circles and ellipses.
#[must_use]
pub fn discontinuities(curve: &Curve3D) -> Vec<Discontinuity> {
    match curve {
        Curve3D::Nurbs(n) => spline_discontinuities(n),
        Curve3D::Polyline(p) => p
            .as_nurbs_curve()
            .map(|c| spline_discontinuities(&c))
            .unwrap_or_default(),
        _ => Vec::new(),
    }
}

/// Whether a curve is one the kernel facets as a spline (a spline or polyline).
#[must_use]
pub fn is_spline(curve: &Curve3D) -> bool {
    matches!(curve, Curve3D::Nurbs(_) | Curve3D::Polyline(_))
}

