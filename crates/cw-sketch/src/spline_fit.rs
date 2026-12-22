//! Spline construction the sketch needs beyond its stored definitions: the curve a fitted
//! spline describes, and cubic approximations of curves known only pointwise (offsets of
//! ellipses and splines).
//!
//! A fitted spline is the minimum-energy degree-5 B-spline through its fit points:
//! - knots: clamped and uniform on [0, 1] with 5·(n − 1) equal spans, so 5·n control points;
//! - fit-point parameters, offset centripetal: `w_i = √(|P_i − P_(i−1)| + e)` with
//!   `e = 1.1 / (5·(n − 1))`, `t_0 = 0`, `t_i = t_(i−1) + w_i / Σw`, the last exactly 1;
//! - the curve minimises `∫ |C′|² + 0.0390625·|C″|² + 0.008·|C‴|²` over [0, 1] (the second
//!   weight to the last digit below) subject to `C(t_i) = P_i` and the conditions below; no
//!   other end conditions.
//!
//! A spline whose first and last fit points coincide (within 1e-6) is closed: the same
//! parameters and knots (the closing chord is a span), and four more rows make the first to
//! fourth derivatives at 1 equal those at 0.
//!
//! A fit point can carry a tangent condition, a vector `v` in handle space. It becomes
//! `C′(t_i) = T`: each side with a neighbour (chord `d` towards the later point, parameter
//! gap `Δt`) gives `T_side = v·(1.5 − 0.5·cos θ)·|d| / Δt`, θ the angle between `v` and `d`;
//! an end uses its one side, any other point the Δt-weighted mean of its two (a closed
//! spline's first point has both, the closing chord before it). A curvature vector `κ`
//! beside a tangent first rescales each side's `T` (see [`side_scale`]) and then adds
//! `C″(t_i) = |T|²·κ`. Read back, a curve's handle-space tangent at a fit point is
//! `C′·Δt / ((1.5 − 0.5·cos θ)·|d|)` per side with the same weighting.

use cw_geom::NurbsCurve3;
use cw_math::{Point3, Vector3};
use cw_nurbs::basis::{basis_function_derivatives, basis_functions, find_span};

use crate::entity::FitCondition;

/// One constraint row: its (control point, coefficient) entries and its right-hand side.
type Row = (Vec<(usize, f64)>, [f64; 3]);

/// The degree of a fitted spline.
pub(crate) const FIT_DEGREE: usize = 5;

/// The energy weights on |C′|², |C″|² and |C‴|².
const ENERGY: [f64; 3] = [1.0, 0.039_062_497_620_798_24, 0.008];

/// The distance within which a fitted spline's first and last fit points close it.
const CLOSE_TOL: f64 = 1e-6;

/// Eight-point Gauss–Legendre nodes and weights on [−1, 1] (exact for the energy's
/// polynomial integrands on each span).
const GAUSS: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_3, 0.101_228_536_290_376_26),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (-0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_26),
];

/// True when the fit points describe a closed spline: three or more, the last on the first.
pub(crate) fn is_closed(points: &[Point3]) -> bool {
    points.len() >= 3 && points[0].distance_to(points[points.len() - 1]) <= CLOSE_TOL
}

/// The parameters of a fitted spline's fit points (module docs); `None` for fewer than two
/// points or a non-finite one.
pub(crate) fn fit_parameters(points: &[Point3]) -> Option<Vec<f64>> {
    let n = points.len();
    if n < 2 {
        return None;
    }
    let e = 1.1 / (5.0 * (n - 1) as f64);
    let w: Vec<f64> = points
        .windows(2)
        .map(|p| (p[0].distance_to(p[1]) + e).sqrt())
        .collect();
    let total: f64 = w.iter().sum();
    if !total.is_finite() {
        return None;
    }
    let mut t = vec![0.0];
    for wi in &w[..w.len() - 1] {
        t.push(t[t.len() - 1] + wi / total);
    }
    t.push(1.0);
    Some(t)
}

/// The sides of fit point `i`: (chord towards the later point, parameter gap) for the side
/// before it and the side after it, where they exist.
fn sides(points: &[Point3], params: &[f64], i: usize) -> Vec<(Vector3, f64)> {
    let last = points.len() - 1;
    let mut out = Vec::new();
    if i > 0 {
        out.push((points[i] - points[i - 1], params[i] - params[i - 1]));
    } else if is_closed(points) {
        out.push((
            points[last] - points[last - 1],
            params[last] - params[last - 1],
        ));
    }
    if i < last {
        out.push((points[i + 1] - points[i], params[i + 1] - params[i]));
    }
    out
}

/// `(1.5 − 0.5·cos θ)·|d|`, θ the angle between `v` and `d` (θ = 90° for a zero vector).
fn side_length(v: Vector3, d: Vector3) -> f64 {
    let (lv, ld) = (v.length(), d.length());
    let cos = if lv > 0.0 && ld > 0.0 {
        v.dot(d) / (lv * ld)
    } else {
        0.0
    };
    (1.5 - 0.5 * cos) * ld
}

/// The factor a side's tangent `t` takes when a curvature vector `kappa` sits beside it
/// (chord `d`, gap `dt`): the side's own curvature estimate `k = |t × a| / |t|³` with
/// `a = (t − d/Δt)/Δt`, floored at `sin 30°·Δt/|d|`, against the requested curvature. A
/// requested curvature below 1e-6 gives 1.44 (1 when the estimate is zero too); otherwise
/// `r = (K/|κ|)^(1/3)`, softened above 1.08 to `(x − 1.08³)/x·0.36 + 1.08` (x = K/|κ|) and
/// kept within [1e-6, 1.44].
fn side_scale(t: Vector3, d: Vector3, dt: f64, kappa: Vector3) -> f64 {
    let a = (t - d * (1.0 / dt)) * (1.0 / dt);
    let lt = t.length();
    let k = if lt > 0.0 {
        t.cross(a).length() / lt.powi(3)
    } else {
        0.0
    };
    let big_k = (0.5 * dt / d.length()).max(k);
    let curvature = kappa.length();
    if curvature < 1e-6 {
        return if big_k > 1e-6 { 1.44 } else { 1.0 };
    }
    let x = big_k / curvature;
    let mut r = x.cbrt();
    if r > 1.08 {
        r = (x - 1.08_f64.powi(3)) / x * 0.36 + 1.08;
    }
    r.clamp(1e-6, 1.44)
}

/// The derivative conditions of `c` at its fit point: `C′(t_i)` and, with a curvature,
/// `C″(t_i)`.
fn derivative_targets(
    points: &[Point3],
    params: &[f64],
    c: &FitCondition,
) -> (Vector3, Option<Vector3>) {
    let mut sum = Vector3::ZERO;
    let mut weight = 0.0;
    for (d, dt) in sides(points, params, c.index) {
        let mut t = c.tangent * (side_length(c.tangent, d) / dt);
        if let Some(kappa) = c.curvature {
            t = t * side_scale(t, d, dt, kappa);
        }
        sum += t * dt;
        weight += dt;
    }
    let t = sum * (1.0 / weight);
    (t, c.curvature.map(|k| k * t.dot(t)))
}

/// The handle-space tangent of `curve` (a fitted spline's curve on [0, 1]) at fit point
/// `index` of `points`, the fit points on their own parameters (module docs); `None` for an
/// index out of range.
pub(crate) fn handle_tangent(
    points: &[Point3],
    curve: &NurbsCurve3,
    index: usize,
) -> Option<Vector3> {
    handle_tangent_on(points, &fit_parameters(points)?, curve, index)
}

/// As [`handle_tangent`] with the fit points at the parameters `params` of `curve` (a piece
/// of a spline keeps its points where they lie on it).
pub(crate) fn handle_tangent_on(
    points: &[Point3],
    params: &[f64],
    curve: &NurbsCurve3,
    index: usize,
) -> Option<Vector3> {
    let u = *params.get(index)?;
    let d1 = curve.eval_mapped(curve.map_parameter(u), 1)[1];
    let derivative = Vector3::new(d1[0], d1[1], d1[2]);
    let mut sum = Vector3::ZERO;
    let mut weight = 0.0;
    for (d, dt) in sides(points, params, index) {
        sum += derivative * (dt * dt / side_length(derivative, d));
        weight += dt;
    }
    Some(sum * (1.0 / weight))
}

/// The curve of a fitted spline's geometry: its stored curve, or the fit of its points
/// under its conditions; `None` for another kind or an unsolvable fit.
pub(crate) fn fitted_spline_curve(g: &crate::entity::CurveGeometry) -> Option<NurbsCurve3> {
    match g {
        crate::entity::CurveGeometry::FittedSpline {
            fit_points,
            conditions,
            curve,
            ..
        } => match curve {
            Some(c) => Some(c.clone()),
            None => fitted_curve_with(fit_points, conditions),
        },
        _ => None,
    }
}

/// The fitted spline through `points` with no conditions (module docs).
pub(crate) fn fitted_curve(points: &[Point3]) -> Option<NurbsCurve3> {
    fitted_curve_with(points, &[])
}

/// The fitted spline through `points` under `conditions` (module docs); `None` for fewer
/// than two points or an unsolvable fit.
pub(crate) fn fitted_curve_with(
    points: &[Point3],
    conditions: &[FitCondition],
) -> Option<NurbsCurve3> {
    let params = fit_parameters(points)?;
    let n = points.len();
    let closed = is_closed(points);
    let p = FIT_DEGREE;
    let spans = 5 * (n - 1);
    let mut knots = vec![0.0; p + 1];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    let m = spans + p;
    // The constraint rows: the fit points, the conditions, the closing rows.
    let mut rows: Vec<Row> = Vec::new();
    let mut basis = [0.0; FIT_DEGREE + 1];
    let mut ders = vec![0.0; 5 * (p + 1)];
    let row_at = |u: f64, order: usize, ders: &mut Vec<f64>| -> Vec<(usize, f64)> {
        let span = find_span(p, &knots, m, u);
        basis_function_derivatives(p, &knots, span, u, order, ders);
        (0..=p)
            .map(|j| (span - p + j, ders[order * (p + 1) + j]))
            .collect()
    };
    for (i, &u) in params.iter().enumerate() {
        let target = [points[i].x, points[i].y, points[i].z];
        if i == n - 1 {
            // The clamped end is the last control point.
            rows.push((vec![(m - 1, 1.0)], target));
            continue;
        }
        let span = find_span(p, &knots, m, u);
        basis_functions(p, &knots, span, u, &mut basis);
        rows.push(((0..=p).map(|j| (span - p + j, basis[j])).collect(), target));
    }
    for c in conditions {
        if c.index >= n || (closed && c.index == n - 1) {
            return None;
        }
        let (t, second) = derivative_targets(points, &params, c);
        rows.push((row_at(params[c.index], 1, &mut ders), [t.x, t.y, t.z]));
        if let Some(k) = second {
            rows.push((row_at(params[c.index], 2, &mut ders), [k.x, k.y, k.z]));
        }
    }
    if closed {
        for order in 1..=4 {
            let mut row = row_at(1.0, order, &mut ders);
            row.extend(
                row_at(0.0, order, &mut ders)
                    .into_iter()
                    .map(|(j, b)| (j, -b)),
            );
            rows.push((row, [0.0; 3]));
        }
    }
    let size = m + rows.len();
    let mut a = vec![vec![0.0; size]; size];
    // The energy's quadratic form, 2·Q in the top-left block.
    for s in 0..spans {
        let (lo, hi) = (s as f64 / spans as f64, (s + 1) as f64 / spans as f64);
        let half = (hi - lo) / 2.0;
        for (x, wq) in GAUSS {
            let u = lo + half * (x + 1.0);
            let span = find_span(p, &knots, m, u);
            basis_function_derivatives(p, &knots, span, u, 3, &mut ders);
            for (k, weight) in ENERGY.iter().enumerate() {
                let row = &ders[(k + 1) * (p + 1)..(k + 2) * (p + 1)];
                let f = 2.0 * weight * wq * half;
                for (i, bi) in row.iter().enumerate() {
                    for (j, bj) in row.iter().enumerate() {
                        a[span - p + i][span - p + j] += f * bi * bj;
                    }
                }
            }
        }
    }
    let mut rhs = vec![[0.0; 3]; m];
    for (r, (row, target)) in rows.iter().enumerate() {
        for &(j, b) in row {
            a[m + r][j] += b;
            a[j][m + r] += b;
        }
        rhs.push(*target);
    }
    let x = solve(a, rhs)?;
    let mut controls: Vec<Point3> = x[..m]
        .iter()
        .map(|c| Point3::new(c[0], c[1], c[2]))
        .collect();
    // The clamped ends are the end fit points exactly.
    controls[0] = points[0];
    controls[m - 1] = points[n - 1];
    NurbsCurve3::create_non_rational(&controls, p, &knots, false).ok()
}

/// The part of `curve` between its parameters `a < b`, reparameterised linearly onto
/// [0, 1]; `None` when the range cannot be extracted.
pub(crate) fn piece_on_unit(curve: &NurbsCurve3, a: f64, b: f64) -> Option<NurbsCurve3> {
    let part = curve.extract(a, b).ok()?;
    let knots: Vec<f64> = part.knots().iter().map(|k| (k - a) / (b - a)).collect();
    match part.weights() {
        Some(w) => {
            NurbsCurve3::create_rational(part.control_points(), part.degree(), &knots, w, false)
        }
        None => {
            NurbsCurve3::create_non_rational(part.control_points(), part.degree(), &knots, false)
        }
    }
    .ok()
}

/// The degree of an interpolating spline: cubic, or lower when there are too few points.
fn interpolation_degree(count: usize) -> usize {
    count.saturating_sub(1).min(3)
}

/// Chord-length parameters in `[0, 1]`; `None` when two consecutive points coincide.
fn chord_parameters(points: &[Point3]) -> Option<Vec<f64>> {
    let mut acc = vec![0.0];
    let mut total = 0.0;
    for w in points.windows(2) {
        let d = w[0].distance_to(w[1]);
        if d <= 0.0 || !d.is_finite() {
            return None;
        }
        total += d;
        acc.push(total);
    }
    Some(acc.into_iter().map(|a| a / total).collect())
}

/// The clamped knot vector by averaging the parameters (degree `p`).
fn averaged_knots(params: &[f64], p: usize) -> Vec<f64> {
    let n = params.len();
    let mut knots = vec![0.0; p + 1];
    for j in 1..n - p {
        let sum: f64 = params[j..j + p].iter().sum();
        knots.push(sum / p as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    knots
}

/// Solve `a · x = b` for three right-hand sides by Gaussian elimination with partial
/// pivoting; `None` for a singular system.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<[f64; 3]>) -> Option<Vec<[f64; 3]>> {
    let n = a.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() <= 1e-14 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                a[row][k] -= f * a[col][k];
            }
            for k in 0..3 {
                b[row][k] -= f * b[col][k];
            }
        }
    }
    let mut x = vec![[0.0; 3]; n];
    for row in (0..n).rev() {
        for k in 0..3 {
            let mut v = b[row][k];
            for c in row + 1..n {
                v -= a[row][c] * x[c][k];
            }
            x[row][k] = v / a[row][row];
        }
    }
    Some(x)
}

/// The spline interpolating `points` in order: cubic (lower degree below four points),
/// chord-length parameters on `[0, 1]`, clamped knots by averaging. `None` for fewer than
/// two points or two consecutive equal points.
fn interpolate(points: &[Point3]) -> Option<NurbsCurve3> {
    if points.len() < 2 {
        return None;
    }
    let p = interpolation_degree(points.len());
    let params = chord_parameters(points)?;
    let knots = averaged_knots(&params, p);
    let n = points.len();
    let mut a = vec![vec![0.0; n]; n];
    let mut basis = [0.0; 4];
    for (row, &u) in params.iter().enumerate() {
        let span = find_span(p, &knots, n, u);
        basis_functions(p, &knots, span, u, &mut basis);
        for (j, &b) in basis.iter().take(p + 1).enumerate() {
            a[row][span - p + j] = b;
        }
    }
    let rhs = points.iter().map(|q| [q.x, q.y, q.z]).collect();
    let x = solve(a, rhs)?;
    let controls: Vec<Point3> = x.iter().map(|c| Point3::new(c[0], c[1], c[2])).collect();
    NurbsCurve3::create_non_rational(&controls, p, &knots, false).ok()
}

/// A cubic approximation of the curve `f` on `[t0, t1]`: the interpolant of evenly spaced
/// samples, refined by doubling the samples until every midpoint between two samples lies
/// within `tol` of it. `None` when no approximation within `tol` is found.
pub(crate) fn approximate(
    f: impl Fn(f64) -> Point3,
    t0: f64,
    t1: f64,
    tol: f64,
) -> Option<NurbsCurve3> {
    const START: usize = 16;
    const MAX_SAMPLES: usize = 8192;
    let mut count = START;
    while count <= MAX_SAMPLES {
        let at = |i: f64| t0 + (t1 - t0) * (i / count as f64);
        let samples: Vec<Point3> = (0..=count).map(|i| f(at(i as f64))).collect();
        if let Some(curve) = interpolate(&samples) {
            let within = (0..count).all(|i| {
                let mid = f(at(i as f64 + 0.5));
                let t = curve.closest_parameter(mid);
                let d = curve.eval_mapped(curve.map_parameter(t), 0)[0];
                mid.distance_to(Point3::new(d[0], d[1], d[2])) <= tol
            });
            if within {
                return Some(curve);
            }
        }
        count *= 2;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(c: &NurbsCurve3, t: f64) -> Point3 {
        let d = c.eval_mapped(c.map_parameter(t), 0)[0];
        Point3::new(d[0], d[1], d[2])
    }

    #[test]
    fn the_interpolant_passes_through_every_point() {
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(5.0, -1.0, 0.0),
        ];
        let c = interpolate(&points).expect("interpolant");
        assert_eq!(c.degree(), 3);
        let params = chord_parameters(&points).expect("params");
        for (p, u) in points.iter().zip(params) {
            assert!(at(&c, u).distance_to(*p) < 1e-12);
        }
    }

    #[test]
    fn two_points_give_a_line_and_three_a_quadratic() {
        let c = interpolate(&[Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)]).expect("line");
        assert_eq!(c.degree(), 1);
        assert!(at(&c, 0.5).distance_to(Point3::new(1.0, 0.0, 0.0)) < 1e-12);
        let c = interpolate(&[
            Point3::ORIGIN,
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
        ])
        .expect("quadratic");
        assert_eq!(c.degree(), 2);
        assert!(interpolate(&[Point3::ORIGIN, Point3::ORIGIN]).is_none());
        assert!(interpolate(&[Point3::ORIGIN]).is_none());
    }

    #[test]
    fn a_fitted_spline_is_the_minimum_energy_quintic_through_its_points() {
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        ];
        let params = fit_parameters(&points).expect("params");
        assert_eq!(params, vec![0.0, 0.5, 1.0]);
        let c = fitted_curve(&points).expect("fit");
        assert_eq!(c.degree(), 5);
        assert_eq!(c.control_point_count(), 15);
        for (p, u) in points.iter().zip(&params) {
            assert!(at(&c, *u).distance_to(*p) < 1e-9, "{u}: {:?}", at(&c, *u));
        }
        // The x control points are linear (x = 4u at their Greville abscissae); the y ones rise
        // to the middle and mirror.
        let ys = [
            0.0,
            0.075_847_6,
            0.220_919_1,
            0.418_655_7,
            0.641_904_3,
            0.849_061_4,
            0.977_889_0,
            1.021_994_7,
        ];
        let knots = c.knots();
        for (i, q) in c.control_points().iter().enumerate() {
            let greville: f64 = knots[i + 1..i + 6].iter().sum::<f64>() / 5.0;
            assert!((q.x - 4.0 * greville).abs() < 1e-9, "x{i}: {}", q.x);
            let y = ys[i.min(14 - i)];
            assert!((q.y - y).abs() < 1e-6, "y{i}: {}", q.y);
        }
        // Uneven spacing: offset centripetal parameters.
        let params = fit_parameters(&[
            Point3::ORIGIN,
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(5.0, 0.0, 0.0),
        ])
        .expect("params");
        let e = 1.1 / 10.0;
        let (w1, w2) = ((1.0f64 + e).sqrt(), (4.0f64 + e).sqrt());
        assert!((params[1] - w1 / (w1 + w2)).abs() < 1e-15);
        assert!(fitted_curve(&[Point3::ORIGIN]).is_none());
    }

    fn derivative(c: &NurbsCurve3, t: f64, order: usize) -> Vector3 {
        let d = c.eval_mapped(c.map_parameter(t), order)[order];
        Vector3::new(d[0], d[1], d[2])
    }

    fn near(a: Vector3, x: f64, y: f64) -> bool {
        (a.x - x).abs() < 1e-5 && (a.y - y).abs() < 1e-5
    }

    #[test]
    fn a_closed_fitted_spline_repeats_its_derivatives_at_the_seam() {
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let points = [
            p(0.0, 0.0),
            p(2.0, 0.0),
            p(2.0, 2.0),
            p(0.0, 2.0),
            p(0.0, 0.0),
        ];
        assert!(is_closed(&points));
        assert_eq!(
            fit_parameters(&points).expect("params"),
            vec![0.0, 0.25, 0.5, 0.75, 1.0]
        );
        let c = fitted_curve(&points).expect("closed fit");
        assert_eq!(c.control_point_count(), 25);
        assert_eq!(c.knots().len(), 31);
        assert!(at(&c, 0.125).distance_to(p(1.0, -0.409_399)) < 1e-5);
        assert!(at(&c, 0.375).distance_to(p(2.409_399, 1.0)) < 1e-5);
        assert!(near(derivative(&c, 0.0, 1), 6.243_838, -6.243_838));
        assert!(near(derivative(&c, 1.0, 1), 6.243_838, -6.243_838));
        assert!(near(derivative(&c, 0.0, 2), 40.098_051, 40.098_051));
        // The evaluator reads derivatives up to the third.
        for k in 1..=3 {
            let (d0, d1) = (derivative(&c, 0.0, k), derivative(&c, 1.0, k));
            assert!(
                (d0 - d1).length() <= 1e-7 * d0.length().max(1.0),
                "order {k}: {d0:?} {d1:?}"
            );
        }
        // An open spline whose ends merely come near is not closed.
        assert!(!is_closed(&[p(0.0, 0.0), p(2.0, 0.0), p(0.0, 2e-6)]));
    }

    #[test]
    fn handle_space_tangents_read_back_the_curve() {
        // (0,0), (2,1), (4,0): handle scale √17/10 and end handles (±0.360979, 0.342243).
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        ];
        let c = fitted_curve(&points).expect("fit");
        let s = 17.0_f64.sqrt() / 10.0;
        let start = handle_tangent(&points, &c, 0).expect("start");
        let end = handle_tangent(&points, &c, 2).expect("end");
        assert!(near(start * s, 0.360_979, 0.342_243), "{start:?}");
        assert!(near(end * s, 0.360_979, -0.342_243), "{end:?}");
        // Conditions equal to the curve's own tangents leave it unchanged.
        let held = fitted_curve_with(
            &points,
            &[
                FitCondition {
                    index: 0,
                    tangent: start,
                    curvature: None,
                },
                FitCondition {
                    index: 2,
                    tangent: end,
                    curvature: None,
                },
            ],
        )
        .expect("conditioned fit");
        for i in 0..=20 {
            let t = f64::from(i) / 20.0;
            assert!(at(&held, t).distance_to(at(&c, t)) < 1e-9);
        }
    }

    #[test]
    fn tangent_conditions_set_the_end_derivatives() {
        // A G1 blend from B(5,1) to T(3,3): handle-space vectors (1.669637, 0) and
        // (1.493369, 0.746684).
        let points = [Point3::new(5.0, 1.0, 0.0), Point3::new(3.0, 3.0, 0.0)];
        let c = fitted_curve_with(
            &points,
            &[
                FitCondition {
                    index: 0,
                    tangent: Vector3::new(1.669_637, 0.0, 0.0),
                    curvature: None,
                },
                FitCondition {
                    index: 1,
                    tangent: Vector3::new(1.493_369, 0.746_684, 0.0),
                    curvature: None,
                },
            ],
        )
        .expect("fit");
        assert_eq!(c.control_point_count(), 10);
        assert!(near(derivative(&c, 0.0, 1), 8.753_308, 0.0));
        assert!(near(derivative(&c, 1.0, 1), 7.003_683, 3.501_841));
        assert!(at(&c, 0.25).distance_to(Point3::new(5.654_870, 1.158_832, 0.0)) < 1e-5);
        assert!(at(&c, 0.5).distance_to(Point3::new(4.206_873, 1.585_948, 0.0)) < 1e-5);
        assert!(at(&c, 0.75).distance_to(Point3::new(2.660_926, 2.209_108, 0.0)) < 1e-5);
    }

    #[test]
    fn a_piece_is_the_exact_part_of_the_curve_on_its_own_unit_range() {
        let points = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        ];
        let c = fitted_curve(&points).expect("fit");
        assert!(at(&c, 0.25).distance_to(Point3::new(1.0, 0.736_093, 0.0)) < 1e-5);
        assert!(near(derivative(&c, 0.25, 1), 4.0, 2.058_233));
        let head = piece_on_unit(&c, 0.0, 0.25).expect("head");
        let tail = piece_on_unit(&c, 0.25, 1.0).expect("tail");
        for i in 0..=10 {
            let t = f64::from(i) / 10.0;
            assert!(at(&head, t).distance_to(at(&c, 0.25 * t)) < 1e-9);
            assert!(at(&tail, t).distance_to(at(&c, 0.25 + 0.75 * t)) < 1e-9);
        }
        // Their handle-space tangents at the split point (handle scales 0.124171 and
        // 0.316228).
        let split = at(&c, 0.25);
        let head_v = handle_tangent(&[points[0], split], &head, 1).expect("head tangent");
        assert!(near(head_v * 0.124_171, 0.099_371, 0.051_132), "{head_v:?}");
        // The tail's fit points sit where they lie on it: (2,1) at (0.5 − 0.25)/0.75 = 1/3.
        let tail_v = handle_tangent_on(
            &[split, points[1], points[2]],
            &[0.0, 1.0 / 3.0, 1.0],
            &tail,
            0,
        )
        .expect("tail tangent");
        assert!(near(tail_v * 0.316_228, 0.302_209, 0.155_504), "{tail_v:?}");
    }

    #[test]
    fn the_approximation_stays_within_tolerance() {
        let circle = |t: f64| Point3::new(2.0 * t.cos(), 2.0 * t.sin(), 0.0);
        let c = approximate(circle, 0.0, std::f64::consts::PI, 1e-6).expect("arc");
        for i in 0..=100 {
            let t = std::f64::consts::PI * f64::from(i) / 100.0;
            let q = circle(t);
            let near = at(&c, c.closest_parameter(q));
            assert!(near.distance_to(q) <= 1.5e-6);
        }
    }
}
