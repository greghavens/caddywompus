//! Spline construction the sketch needs beyond its stored definitions: the curve a fitted
//! spline describes (the cubic interpolating its fit points) and cubic approximations of
//! curves known only pointwise (offsets of ellipses and splines).

use cw_geom::NurbsCurve3;
use cw_math::Point3;
use cw_nurbs::basis::{basis_functions, find_span};

/// The degree of an interpolating spline: cubic, or lower when there are too few points.
fn interpolation_degree(count: usize) -> usize {
    count.saturating_sub(1).min(3)
}

/// Chord-length parameters in `[0, 1]`; `None` when two consecutive points coincide.
pub(crate) fn chord_parameters(points: &[Point3]) -> Option<Vec<f64>> {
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
pub(crate) fn interpolate(points: &[Point3]) -> Option<NurbsCurve3> {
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
