//! Spline construction the sketch needs beyond its stored definitions: the curve a fitted
//! spline describes, and cubic approximations of curves known only pointwise (offsets of
//! ellipses and splines).
//!
//! A fitted spline is the minimum-energy degree-5 B-spline through its fit points:
//! - knots: clamped and uniform on [0, 1] with 5·(n − 1) equal spans, so 5·n control points;
//! - fit-point parameters, offset centripetal: `w_i = √(|P_i − P_(i−1)| + e)` with
//!   `e = 1.1 / (5·(n − 1))`, `t_0 = 0`, `t_i = t_(i−1) + w_i / Σw`, the last exactly 1;
//! - the curve minimises `∫ |C′|² + 0.0390625·|C″|² + 0.008·|C‴|²` over [0, 1] (the second
//!   weight to the last digit below) subject only to `C(t_i) = P_i`; no end conditions.

use cw_geom::NurbsCurve3;
use cw_math::Point3;
use cw_nurbs::basis::{basis_function_derivatives, basis_functions, find_span};

/// The degree of a fitted spline.
pub(crate) const FIT_DEGREE: usize = 5;

/// The energy weights on |C′|², |C″|² and |C‴|².
const ENERGY: [f64; 3] = [1.0, 0.039_062_497_620_798_24, 0.008];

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

/// The fitted spline through `points` (module docs); `None` for fewer than two points or an
/// unsolvable fit.
pub(crate) fn fitted_curve(points: &[Point3]) -> Option<NurbsCurve3> {
    let params = fit_parameters(points)?;
    let n = points.len();
    let p = FIT_DEGREE;
    let spans = 5 * (n - 1);
    let mut knots = vec![0.0; p + 1];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    let m = spans + p;
    let size = m + n;
    let mut a = vec![vec![0.0; size]; size];
    // The energy's quadratic form, 2·Q in the top-left block.
    let mut ders = vec![0.0; 4 * (p + 1)];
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
    // The interpolation constraints C(t_i) = P_i; the last pins the last control point.
    let mut basis = [0.0; FIT_DEGREE + 1];
    for (row, &u) in params.iter().enumerate() {
        let r = m + row;
        if row == n - 1 {
            a[r][m - 1] = 1.0;
            a[m - 1][r] = 1.0;
            continue;
        }
        let span = find_span(p, &knots, m, u);
        basis_functions(p, &knots, span, u, &mut basis);
        for (j, &b) in basis.iter().enumerate() {
            a[r][span - p + j] = b;
            a[span - p + j][r] = b;
        }
    }
    let mut rhs = vec![[0.0; 3]; m];
    rhs.extend(points.iter().map(|q| [q.x, q.y, q.z]));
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
