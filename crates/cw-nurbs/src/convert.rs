//! Exact NURBS forms of lines, polylines, circular and elliptical arcs.
//!
//! These back the `asNurbsCurve` conversions of the analytic curve types.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use crate::curve::NurbsCurve;
use crate::error::{NurbsError, invalid};
use crate::point::{ControlPoint, Homogeneous};

/// Distance between two points as the conversions measure it: `√(dy² + dx² + dz²)`, the
/// squares summed in that order.
fn chord(a: [f64; 3], b: [f64; 3]) -> f64 {
    let (dx, dy, dz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// A degree-1 curve from `start` to `end` over `[0, L]` (knots `[0, 0, L, L]`), `L` the
/// distance between them.
///
/// # Errors
/// `invalid argument startPoint` / `endPoint` for a non-finite coordinate.
pub fn line_segment<P: ControlPoint>(start: P, end: P) -> Result<NurbsCurve<P>, NurbsError> {
    if !start.is_finite() {
        return invalid("startPoint");
    }
    if !end.is_finite() {
        return invalid("endPoint");
    }
    let l = chord(start.xyz(), end.xyz());
    NurbsCurve::create_non_rational(&[start, end], 1, &[0.0, 0.0, l, l], false)
}

/// Span of `t` in `knots` for a curve of order `order`: a bisection over knot indices
/// `[order − 1, K − order]` that stops at `knots[mid] <= t < knots[mid + 1]`, clamped to
/// `[0, K − 2]`. At the last knot value it ends on the zero-width span between the final
/// copies.
fn polyline_span(knots: &[f64], order: usize, t: f64) -> usize {
    let kc = knots.len() as isize;
    let (mut lo, mut hi) = (order as isize - 1, kc - order as isize);
    let mut mid = (lo + hi) / 2;
    while lo < hi {
        let m = mid as usize;
        if knots[m] <= t {
            if t < knots[m + 1] {
                break;
            }
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
        mid = (lo + hi) / 2;
    }
    mid.max(0).min(kc - 2) as usize
}

/// A degree-1 curve through `points`, parameterised by accumulated chord length.
///
/// The parameters are `t₀ = 0`, `tᵢ = tᵢ₋₁ + ‖Pᵢ − Pᵢ₋₁‖` and the knots
/// `[t₀, t₀, t₁, …, t_(n−1), t_(n−1)]`. The control points solve the interpolation system
/// `A·X = P`: row 0 and row `n − 1` are unit rows, and each interior row `i` holds the two
/// basis values at `tᵢ` (`1 − u`, `u`) in columns `s − 1` and `s` of the span `s` found by
/// [`polyline_span`], written into the flat row-major matrix (a column past the end spills
/// into the next row). The system is solved by Crout elimination with partial pivoting and
/// no guard against a zero pivot, one coordinate at a time. For distinct consecutive points
/// the matrix is the identity and the control points are the given points; a repeated
/// interior or last vertex makes every control point NaN, a repeated first vertex does not.
///
/// # Errors
/// `invalid argument points` for fewer than 2 points or a non-finite coordinate.
pub fn polyline<P: ControlPoint>(points: &[P]) -> Result<NurbsCurve<P>, NurbsError> {
    if points.len() < 2 || points.iter().any(|p| !p.is_finite()) {
        return invalid("points");
    }
    let n = points.len();
    let xyz: Vec<[f64; 3]> = points.iter().map(|p| p.xyz()).collect();
    let mut t = vec![0.0; n];
    for i in 1..n {
        t[i] = t[i - 1] + chord(xyz[i - 1], xyz[i]);
    }
    let mut knots = Vec::with_capacity(n + 2);
    knots.push(t[0]);
    knots.extend_from_slice(&t);
    knots.push(t[n - 1]);
    let mut a = vec![0.0f64; n * n];
    a[0] = 1.0;
    for i in 1..n - 1 {
        let s = polyline_span(&knots, 2, t[i]);
        let delta = knots[s + 1] - knots[s];
        let u = (t[i] - knots[s]) / delta;
        let (v0, v1) = (1.0 - u, u);
        if let Some(c) = (i * n + s).checked_sub(1) {
            if c < n * n {
                a[c] = v0;
            }
        }
        if i * n + s < n * n {
            a[i * n + s] = v1;
        }
    }
    a[n * n - 1] = 1.0;
    let perm = crout(&mut a, n);
    let mut out = vec![[0.0f64; 3]; n];
    for c in 0..3 {
        let mut b: Vec<f64> = xyz.iter().map(|p| p[c]).collect();
        solve(&a, &perm, n, &mut b);
        for (o, v) in out.iter_mut().zip(b) {
            o[c] = v;
        }
    }
    let cps: Vec<P> = out.into_iter().map(P::from_xyz).collect();
    NurbsCurve::create_non_rational(&cps, 1, &knots, false)
}

/// In-place Crout decomposition with partial pivoting of the `n × n` row-major matrix `a`
/// (unit upper diagonal). Returns the pivot rows. A zero pivot is kept as it is, so later
/// divisions by it give infinities or NaN.
fn crout(a: &mut [f64], n: usize) -> Vec<usize> {
    let mut perm = vec![0usize; n];
    for j in 0..n {
        let mut big = 0.0f64;
        let mut imax = j;
        for i in 0..n {
            let mut s = a[i * n + j];
            for k in 0..i.min(j) {
                s -= a[i * n + k] * a[k * n + j];
            }
            if i < j {
                a[i * n + j] = s / a[i * n + i];
            } else {
                a[i * n + j] = s;
                if big < s.abs() {
                    big = s.abs();
                    imax = i;
                }
            }
        }
        perm[j] = imax;
        if imax != j {
            for k in 0..n {
                a.swap(j * n + k, imax * n + k);
            }
        }
    }
    perm
}

/// Solves `A·x = b` in place from the decomposition of [`crout`]: forward substitution
/// from the first nonzero entry (always dividing by the diagonal), then back substitution
/// with the unit upper triangle.
fn solve(a: &[f64], perm: &[usize], n: usize, b: &mut [f64]) {
    let mut first: Option<usize> = None;
    for i in 0..n {
        let mut s = b[perm[i]];
        b[perm[i]] = b[i];
        match first {
            None => {
                if s != 0.0 {
                    first = Some(i);
                }
            }
            Some(start) => {
                for j in start..i {
                    s -= a[i * n + j] * b[j];
                }
            }
        }
        b[i] = s / a[i * n + i];
    }
    for i in (0..n.saturating_sub(1)).rev() {
        let mut s = b[i];
        for j in i + 1..n {
            s -= a[i * n + j] * b[j];
        }
        b[i] = s;
    }
}

/// The elliptical arc `center + a·cos θ·x_axis + b·sin θ·y_axis` for `θ` from `start_angle`
/// to `end_angle` (radians; `2π` is added to the end until it is not before the start) as a
/// non-periodic rational quadratic curve over the angle range itself.
///
/// `x_axis` and `y_axis` are used as given (pass unit, perpendicular vectors for a true
/// ellipse). The sweep is split into `n` equal segments of angle `d`: one up to `π/2`, two
/// up to `π`, three up to `3π/2`, four beyond (any sweep). The knots are the start angle
/// three times, the running sums `start + d`, `+ d`, … twice each and the end angle three
/// times. In the unit frame the first point is `(cos a, sin a)` with weight 1, the second
/// `(cos a − t·sin a, sin a + t·cos a)` with `t = tan(d/2)` and weight `cos(d/2)`, and every
/// later point is the point two places before it rotated by `d`, the weights alternating
/// `1, cos(d/2)`.
///
/// # Errors
/// `invalid argument center` / `xAxis` / `yAxis` for a non-finite coordinate,
/// `majorRadius` / `minorRadius` for a radius that is not finite and positive, and
/// `startAngle` / `endAngle` for non-finite angles.
#[allow(clippy::too_many_arguments)]
pub fn elliptical_arc<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    if !center.is_finite() {
        return invalid("center");
    }
    if !(P::ORIGIN + x_axis).is_finite() {
        return invalid("xAxis");
    }
    if !(P::ORIGIN + y_axis).is_finite() {
        return invalid("yAxis");
    }
    if !(major_radius.is_finite() && major_radius > 0.0) {
        return invalid("majorRadius");
    }
    if !(minor_radius.is_finite() && minor_radius > 0.0) {
        return invalid("minorRadius");
    }
    if !start_angle.is_finite() {
        return invalid("startAngle");
    }
    if !end_angle.is_finite() {
        return invalid("endAngle");
    }
    let mut end_angle = end_angle;
    while end_angle < start_angle {
        end_angle += TAU;
    }
    let (a, b) = (start_angle, end_angle);
    let sweep = b - a;
    let narcs = if !(FRAC_PI_2 < sweep) {
        1
    } else if !(PI < sweep) {
        2
    } else if !(3.0 * FRAC_PI_2 < sweep) {
        3
    } else {
        4
    };
    let d = sweep / narcs as f64;
    let (ca, sa) = (a.cos(), a.sin());
    let h = d * 0.5;
    let c = h.cos();
    let tn = h.tan();
    // Weighted unit-frame points `(w·x, w·y, w)`.
    let mut unit: Vec<[f64; 3]> = Vec::with_capacity(2 * narcs + 1);
    unit.push([ca, sa, 1.0]);
    let q = tn * c;
    unit.push([c * ca - q * sa, q * ca + c * sa, c]);
    let (cd, sd) = (d.cos(), d.sin());
    for k in 2..=2 * narcs {
        let [x, y, w] = unit[k - 2];
        unit.push([cd * x - sd * y, sd * x + cd * y, w]);
    }
    // Frame rows `[R·A_i, r·B_i, C_i]`; each point is divided by its weight, mapped with
    // the `y` term first, and multiplied back.
    let ax = (P::ORIGIN + x_axis).xyz();
    let bx = (P::ORIGIN + y_axis).xyz();
    let cx = center.xyz();
    let rows: [[f64; 3]; 3] =
        std::array::from_fn(|i| [major_radius * ax[i], minor_radius * bx[i], cx[i]]);
    let hw: Vec<Homogeneous> = unit
        .iter()
        .map(|&[wx, wy, w]| {
            let (x, y) = (wx / w, wy / w);
            let out: [f64; 3] =
                std::array::from_fn(|i| (y * rows[i][1] + x * rows[i][0]) + rows[i][2]);
            [out[0] * w, out[1] * w, out[2] * w, w]
        })
        .collect();
    let mut knots = Vec::with_capacity(2 * narcs + 4);
    knots.extend([a; 3]);
    let mut r = a;
    for _ in 1..narcs {
        r = d + r;
        knots.extend([r, r]);
    }
    knots.extend([b; 3]);
    Ok(NurbsCurve::from_stored(2, knots, hw, true, false))
}

/// A circular arc of `radius` (see [`elliptical_arc`] with equal radii).
///
/// # Errors
/// `invalid argument radius` for a radius that is not finite and positive; angle errors as
/// [`elliptical_arc`].
pub fn circular_arc<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    if !(radius.is_finite() && radius > 0.0) {
        return invalid("radius");
    }
    elliptical_arc(
        center,
        x_axis,
        y_axis,
        radius,
        radius,
        start_angle,
        end_angle,
    )
}

/// A full circle (angle `0` to `2π`, four segments, knots over `[0, 2π]`), closed but not
/// periodic.
///
/// # Errors
/// As [`circular_arc`].
pub fn circle<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    radius: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    circular_arc(center, x_axis, y_axis, radius, 0.0, TAU)
}
