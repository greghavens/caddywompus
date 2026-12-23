//! NURBS constructions the readers need beyond the NURBS layer: Bézier segments from
//! power-basis polynomials, conic arcs, ruled, extruded and revolved surfaces, and global
//! interpolation of points (curves and surface grids) for shapes with no exact NURBS
//! form (offset curves and surfaces), with the sampling that holds them to a tolerance.

use cw_math::{Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties};

use crate::error::{Result, TranslatorError};

fn fail(e: cw_nurbs::NurbsError) -> TranslatorError {
    TranslatorError::failed(format!("NURBS construction: {e}"))
}

/// The control points and weights of a curve (weights 1 for a non-rational curve).
#[must_use]
pub fn parts(c: &NurbsCurve3) -> (Vec<Point3>, Vec<f64>) {
    let p = c.control_points().to_vec();
    let w = c.weights().unwrap_or_else(|| vec![1.0; p.len()]);
    (p, w)
}

/// A curve from control points, weights and knots: non-rational when every weight is 1.
///
/// # Errors
/// Data the NURBS layer refuses.
pub fn curve(
    points: &[Point3],
    weights: &[f64],
    degree: usize,
    knots: &[f64],
) -> Result<NurbsCurve3> {
    if weights.iter().all(|w| (*w - 1.0).abs() < 1e-15) {
        NurbsCurve3::create_non_rational(points, degree, knots, false).map_err(fail)
    } else {
        NurbsCurve3::create_rational(points, degree, knots, weights, false).map_err(fail)
    }
}

/// A surface from a control net (u-major: point `(i, j)` at `i * count_v + j`), weights
/// and knots; non-rational when every weight is 1.
///
/// # Errors
/// Data the NURBS layer refuses.
#[allow(clippy::too_many_arguments)]
pub fn surface(
    degree_u: usize,
    degree_v: usize,
    count_u: usize,
    count_v: usize,
    points: &[Point3],
    weights: &[f64],
    knots_u: &[f64],
    knots_v: &[f64],
) -> Result<NurbsSurface> {
    let w: &[f64] = if weights.iter().all(|w| (*w - 1.0).abs() < 1e-15) {
        &[]
    } else {
        weights
    };
    // A rational surface states it in both directions.
    let props = if w.is_empty() {
        NurbsSurfaceProperties::NONE
    } else {
        NurbsSurfaceProperties::RATIONAL
    };
    NurbsSurface::create(
        degree_u, degree_v, count_u, count_v, points, knots_u, knots_v, w, props, props,
    )
    .map_err(fail)
}

/// A straight segment as a degree-1 curve on `[0, 1]`.
///
/// # Errors
/// Coincident or non-finite points.
pub fn line(a: Point3, b: Point3) -> Result<NurbsCurve3> {
    NurbsCurve3::create_non_rational(&[a, b], 1, &[0.0, 0.0, 1.0, 1.0], false).map_err(fail)
}

/// The Bézier control points of the polynomial `c[0] + c[1] s + ... + c[n] s^n` over
/// `s` in `[0, h]` (coefficients as coordinate triples).
#[must_use]
pub fn power_to_bezier(c: &[[f64; 3]], h: f64) -> Vec<Point3> {
    let n = c.len().saturating_sub(1);
    // Scale to the unit interval, then b_k = sum_{i<=k} C(k,i)/C(n,i) a_i.
    let scaled: Vec<[f64; 3]> = c
        .iter()
        .enumerate()
        .map(|(i, v)| {
            let f = h.powi(i32::try_from(i).unwrap_or(0));
            [v[0] * f, v[1] * f, v[2] * f]
        })
        .collect();
    let binom = |n: usize, k: usize| -> f64 {
        (0..k).fold(1.0, |acc, j| acc * (n - j) as f64 / (j + 1) as f64)
    };
    (0..=n)
        .map(|k| {
            let mut p = [0.0; 3];
            for (i, a) in scaled.iter().enumerate().take(k + 1) {
                let f = binom(k, i) / binom(n, i);
                for d in 0..3 {
                    p[d] += f * a[d];
                }
            }
            Point3::new(p[0], p[1], p[2])
        })
        .collect()
}

/// A rational quadratic arc from `p0` to `p2` with the tangent lines meeting at `p1` and
/// middle weight `w` (1 a parabola, below 1 an ellipse, above 1 a hyperbola).
///
/// # Errors
/// Degenerate points.
pub fn conic_arc(p0: Point3, p1: Point3, p2: Point3, w: f64) -> Result<NurbsCurve3> {
    curve(
        &[p0, p1, p2],
        &[1.0, w, 1.0],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    )
}

/// The curve with its clamped knots mapped linearly onto `[a, b]`.
///
/// # Errors
/// A refused curve.
pub fn reparametrized(c: &NurbsCurve3, a: f64, b: f64) -> Result<NurbsCurve3> {
    let c = c.to_clamped();
    let r = c.parameter_range();
    let k: Vec<f64> = c
        .knots()
        .iter()
        .map(|t| a + (t - r.start) / (r.end - r.start) * (b - a))
        .collect();
    let (p, w) = parts(&c);
    curve(&p, &w, c.degree(), &k)
}

/// Two curves brought to one degree and one knot vector on `[0, 1]`.
///
/// # Errors
/// A refused curve.
pub fn compatible(a: &NurbsCurve3, b: &NurbsCurve3) -> Result<(NurbsCurve3, NurbsCurve3)> {
    let mut a = reparametrized(a, 0.0, 1.0)?;
    let mut b = reparametrized(b, 0.0, 1.0)?;
    let p = a.degree().max(b.degree());
    a.elevate_degree(p - a.degree());
    b.elevate_degree(p - b.degree());
    let interior = |c: &NurbsCurve3| -> Vec<(f64, usize)> {
        let k = c.knots();
        let mut out: Vec<(f64, usize)> = Vec::new();
        for &t in &k[p + 1..k.len() - p - 1] {
            match out.last_mut() {
                Some((v, m)) if (*v - t).abs() < 1e-12 => *m += 1,
                _ => out.push((t, 1)),
            }
        }
        out
    };
    let (ka, kb) = (interior(&a), interior(&b));
    let mult = |list: &[(f64, usize)], t: f64| {
        list.iter()
            .find(|(v, _)| (v - t).abs() < 1e-12)
            .map_or(0, |(_, m)| *m)
    };
    for &(t, m) in &kb {
        let have = mult(&ka, t);
        if m > have {
            a.insert_knot(t, m - have).map_err(fail)?;
        }
    }
    for &(t, m) in &ka {
        let have = mult(&kb, t);
        if m > have {
            b.insert_knot(t, m - have).map_err(fail)?;
        }
    }
    // Snap equal knots to one value so the vectors compare equal.
    let kn = a.knots().to_vec();
    let (pb, wb) = parts(&b);
    let b = curve(&pb, &wb, p, &kn)?;
    Ok((a, b))
}

/// The ruled surface from curve `a` (v = 0) to curve `b` (v = 1), u along the curves on
/// `[0, 1]` (both curves taken by their normalised parameters).
///
/// # Errors
/// Curves that cannot be made compatible.
pub fn ruled(a: &NurbsCurve3, b: &NurbsCurve3) -> Result<NurbsSurface> {
    let (a, b) = compatible(a, b)?;
    let (pa, wa) = parts(&a);
    let (pb, wb) = parts(&b);
    let mut pts = Vec::with_capacity(2 * pa.len());
    let mut ws = Vec::with_capacity(2 * pa.len());
    for i in 0..pa.len() {
        pts.extend([pa[i], pb[i]]);
        ws.extend([wa[i], wb[i]]);
    }
    surface(
        a.degree(),
        1,
        pa.len(),
        2,
        &pts,
        &ws,
        a.knots(),
        &[0.0, 0.0, 1.0, 1.0],
    )
}

/// The surface swept by curve `c` along `d`: u along the curve (its own parameters), v
/// from 0 (the curve) to 1 (the curve moved by `d`).
///
/// # Errors
/// A refused surface.
pub fn extrude(c: &NurbsCurve3, d: Vector3) -> Result<NurbsSurface> {
    let c = c.to_clamped();
    let (p, w) = parts(&c);
    let mut pts = Vec::with_capacity(2 * p.len());
    let mut ws = Vec::with_capacity(2 * p.len());
    for i in 0..p.len() {
        pts.extend([p[i], p[i] + d]);
        ws.extend([w[i], w[i]]);
    }
    surface(
        c.degree(),
        1,
        p.len(),
        2,
        &pts,
        &ws,
        c.knots(),
        &[0.0, 0.0, 1.0, 1.0],
    )
}

/// The point `p` turned by `angle` about the axis through `o` along the unit `axis`
/// (right-handed).
#[must_use]
pub fn rotate(p: Point3, o: Point3, axis: Vector3, angle: f64) -> Point3 {
    let foot = o + axis * (p - o).dot(axis);
    let d = p - foot;
    let (s, c) = angle.sin_cos();
    foot + d * c + axis.cross(d) * s
}

/// The surface of revolution of curve `c` about the axis through `o` along `axis`,
/// turned right-handedly from angle `a0` to `a1` (radians): u along the curve (its own
/// parameters), v around the axis on `[0, 1]`.
///
/// # Errors
/// A zero axis, an empty or over-full turn, or a refused surface.
pub fn revolve(
    c: &NurbsCurve3,
    o: Point3,
    axis: Vector3,
    a0: f64,
    a1: f64,
) -> Result<NurbsSurface> {
    if axis.length() < 1e-15 {
        return Err(TranslatorError::invalid("revolution about a zero axis"));
    }
    let axis = axis.normalized();
    let theta = a1 - a0;
    if !(theta > 1e-12 && theta <= 2.0 * std::f64::consts::PI + 1e-9) {
        return Err(TranslatorError::invalid("revolution angle out of range"));
    }
    let narcs = ((theta / std::f64::consts::FRAC_PI_2) - 1e-9)
        .ceil()
        .max(1.0) as usize;
    let dt = theta / narcs as f64;
    let wm = (dt / 2.0).cos();
    let mut kv = vec![0.0; 3];
    for k in 1..narcs {
        let t = k as f64 / narcs as f64;
        kv.extend([t, t]);
    }
    kv.extend([1.0; 3]);
    let c = c.to_clamped();
    let (p, w) = parts(&c);
    let nv = 2 * narcs + 1;
    let mut pts = Vec::with_capacity(p.len() * nv);
    let mut ws = Vec::with_capacity(p.len() * nv);
    for (pj, wj) in p.iter().zip(&w) {
        let foot = o + axis * (*pj - o).dot(axis);
        let d = *pj - foot;
        let at = |ang: f64, r: f64| {
            let (s, cs) = ang.sin_cos();
            foot + (d * cs + axis.cross(d) * s) * r
        };
        for k in 0..narcs {
            let s = a0 + k as f64 * dt;
            pts.push(at(s, 1.0));
            ws.push(*wj);
            pts.push(at(s + dt / 2.0, 1.0 / wm));
            ws.push(wj * wm);
        }
        pts.push(at(a1, 1.0));
        ws.push(*wj);
    }
    surface(c.degree(), 2, p.len(), nv, &pts, &ws, c.knots(), &kv)
}

/// The B-spline basis functions of degree `p` at `t` (all `n` of them).
fn basis(knots: &[f64], p: usize, n: usize, t: f64) -> Vec<f64> {
    let mut span = p;
    while span + 1 < n && knots[span + 1] <= t {
        span += 1;
    }
    let mut out = vec![0.0; n];
    let mut nb = vec![0.0; p + 1];
    nb[0] = 1.0;
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    for j in 1..=p {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let den = right[r + 1] + left[j - r];
            let tmp = if den.abs() < 1e-300 { 0.0 } else { nb[r] / den };
            nb[r] = saved + right[r + 1] * tmp;
            saved = left[j - r] * tmp;
        }
        nb[j] = saved;
    }
    for (k, v) in nb.iter().enumerate() {
        out[span - p + k] = *v;
    }
    out
}

/// Solves `a x = b` (dense, partial pivoting) for several right-hand sides at once.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<[f64; 3]>) -> Result<Vec<[f64; 3]>> {
    let n = a.len();
    for col in 0..n {
        let piv = (col..n)
            .max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))
            .unwrap_or(col);
        if a[piv][col].abs() < 1e-14 {
            return Err(TranslatorError::failed("interpolation system is singular"));
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in col + 1..n {
            let f = a[r][col] / a[col][col];
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                a[r][k] -= f * a[col][k];
            }
            for d in 0..3 {
                b[r][d] -= f * b[col][d];
            }
        }
    }
    let mut x = vec![[0.0; 3]; n];
    for r in (0..n).rev() {
        let mut v = b[r];
        for k in r + 1..n {
            for d in 0..3 {
                v[d] -= a[r][k] * x[k][d];
            }
        }
        for d in 0..3 {
            x[r][d] = v[d] / a[r][r];
        }
    }
    Ok(x)
}

/// Normalised chord-length parameters of points (uniform when they all coincide).
#[must_use]
pub fn chord_params(points: &[Point3]) -> Vec<f64> {
    let mut acc = vec![0.0];
    for w in points.windows(2) {
        let l = acc[acc.len() - 1] + w[0].distance_to(w[1]);
        acc.push(l);
    }
    let total = acc[acc.len() - 1];
    let n = points.len().max(2) - 1;
    acc.iter()
        .enumerate()
        .map(|(i, l)| {
            if total > 0.0 {
                l / total
            } else {
                i as f64 / n as f64
            }
        })
        .collect()
}

/// The knots for interpolation at `params` by averaging.
fn averaged_knots(params: &[f64], p: usize) -> Vec<f64> {
    let n = params.len();
    let mut k = vec![params[0]; p + 1];
    for j in 1..n - p {
        k.push(params[j..j + p].iter().sum::<f64>() / p as f64);
    }
    k.extend(std::iter::repeat_n(params[n - 1], p + 1));
    k
}

/// Control points interpolating `points` at `params` with the given knots.
fn interpolate_points(
    points: &[Point3],
    params: &[f64],
    knots: &[f64],
    p: usize,
) -> Result<Vec<Point3>> {
    let n = points.len();
    let a: Vec<Vec<f64>> = params.iter().map(|t| basis(knots, p, n, *t)).collect();
    let b: Vec<[f64; 3]> = points.iter().map(|q| [q.x, q.y, q.z]).collect();
    Ok(solve(a, b)?
        .into_iter()
        .map(|v| Point3::new(v[0], v[1], v[2]))
        .collect())
}

/// The degree-`degree` (or fewer, for few points) curve through `points` at `params`.
///
/// # Errors
/// Fewer than two points, parameters that do not increase, or a singular system.
pub fn interpolate(points: &[Point3], params: &[f64], degree: usize) -> Result<NurbsCurve3> {
    if points.len() < 2 || params.len() != points.len() {
        return Err(TranslatorError::invalid(
            "interpolation needs two points or more",
        ));
    }
    if params.windows(2).any(|w| w[1] <= w[0]) {
        return Err(TranslatorError::invalid(
            "interpolation parameters must increase",
        ));
    }
    let p = degree.min(points.len() - 1).max(1);
    let knots = averaged_knots(params, p);
    let cps = interpolate_points(points, params, &knots, p)?;
    NurbsCurve3::create_non_rational(&cps, p, &knots, false).map_err(fail)
}

/// The surface through a grid of points (`grid[i][j]` at `(us[i], vs[j])`).
///
/// # Errors
/// A ragged or too small grid, or a singular system.
pub fn interpolate_grid(
    grid: &[Vec<Point3>],
    us: &[f64],
    vs: &[f64],
    degree: usize,
) -> Result<NurbsSurface> {
    let (nu, nv) = (us.len(), vs.len());
    if grid.len() != nu || grid.iter().any(|r| r.len() != nv) || nu < 2 || nv < 2 {
        return Err(TranslatorError::invalid(
            "interpolation grid is ragged or too small",
        ));
    }
    let (pu, pv) = (degree.min(nu - 1).max(1), degree.min(nv - 1).max(1));
    let (ku, kv) = (averaged_knots(us, pu), averaged_knots(vs, pv));
    let rows: Vec<Vec<Point3>> = grid
        .iter()
        .map(|r| interpolate_points(r, vs, &kv, pv))
        .collect::<Result<_>>()?;
    let mut net = vec![Point3::new(0.0, 0.0, 0.0); nu * nv];
    for j in 0..nv {
        let col: Vec<Point3> = rows.iter().map(|r| r[j]).collect();
        for (i, p) in interpolate_points(&col, us, &ku, pu)?
            .into_iter()
            .enumerate()
        {
            net[i * nv + j] = p;
        }
    }
    surface(pu, pv, nu, nv, &net, &[], &ku, &kv)
}

/// A cubic curve through samples of `f` over `[t0, t1]`, refined (doubling the samples,
/// up to 1024) until the curve is within `tol` of `f` halfway between the samples.
///
/// # Errors
/// A function that fails to evaluate, or an interpolation failure.
pub fn approximate_curve(
    f: &dyn Fn(f64) -> Option<Point3>,
    t0: f64,
    t1: f64,
    tol: f64,
) -> Result<NurbsCurve3> {
    use cw_math::eval::CurveEvaluator;
    let bad = || TranslatorError::failed("curve to approximate does not evaluate");
    let mut n = 16usize;
    loop {
        let ts: Vec<f64> = (0..=n)
            .map(|k| t0 + (t1 - t0) * k as f64 / n as f64)
            .collect();
        let pts: Vec<Point3> = ts
            .iter()
            .map(|t| f(*t).ok_or_else(bad))
            .collect::<Result<_>>()?;
        let params: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let c = interpolate(&pts, &params, 3)?;
        let mut worst: f64 = 0.0;
        for k in 0..n {
            let s = (k as f64 + 0.5) / n as f64;
            let q = f(t0 + (t1 - t0) * s).ok_or_else(bad)?;
            let on = c
                .evaluate(s, 0)
                .map_err(|e| TranslatorError::failed(format!("{e:?}")))?
                .point;
            worst = worst.max(on.distance_to(q));
        }
        if worst <= tol || n >= 1024 {
            return Ok(c);
        }
        n *= 2;
    }
}

/// A bicubic surface through samples of `f` over `[u0, u1] x [v0, v1]`, refined as
/// [`approximate_curve`] (up to 128 by 128 samples).
///
/// # Errors
/// A function that fails to evaluate, or an interpolation failure.
pub fn approximate_surface(
    f: &dyn Fn(f64, f64) -> Option<Point3>,
    (u0, u1): (f64, f64),
    (v0, v1): (f64, f64),
    tol: f64,
) -> Result<NurbsSurface> {
    use cw_math::eval::SurfaceEvaluator;
    let bad = || TranslatorError::failed("surface to approximate does not evaluate");
    let mut n = 8usize;
    loop {
        let params: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let grid: Vec<Vec<Point3>> = params
            .iter()
            .map(|s| {
                params
                    .iter()
                    .map(|t| f(u0 + (u1 - u0) * s, v0 + (v1 - v0) * t).ok_or_else(bad))
                    .collect::<Result<Vec<_>>>()
            })
            .collect::<Result<_>>()?;
        let srf = interpolate_grid(&grid, &params, &params, 3)?;
        let mut worst: f64 = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (s, t) = ((i as f64 + 0.5) / n as f64, (j as f64 + 0.5) / n as f64);
                let q = f(u0 + (u1 - u0) * s, v0 + (v1 - v0) * t).ok_or_else(bad)?;
                let on = srf
                    .evaluate(cw_math::Point2::new(s, t), 0)
                    .map_err(|e| TranslatorError::failed(format!("{e:?}")))?
                    .point;
                worst = worst.max(on.distance_to(q));
            }
        }
        if worst <= tol || n >= 128 {
            return Ok(srf);
        }
        n *= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point2;
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    use std::f64::consts::PI;

    fn at(c: &NurbsCurve3, t: f64) -> Point3 {
        c.evaluate(t, 0).unwrap().point
    }

    #[test]
    fn power_basis_segments() {
        // x = 1 + 2s + 3s^2 + 4s^3 on [0, 0.5].
        let c = [
            [1.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [3.0, 0.0, 0.0],
            [4.0, 0.0, 1.0],
        ];
        let b = power_to_bezier(&c, 0.5);
        let k = [0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5];
        let n = NurbsCurve3::create_non_rational(&b, 3, &k, false).unwrap();
        for s in [0.0, 0.1, 0.25, 0.4, 0.5] {
            let p = at(&n, s);
            let x = 1.0 + 2.0 * s + 3.0 * s * s + 4.0 * s * s * s;
            assert!((p.x - x).abs() < 1e-12 && (p.y - s).abs() < 1e-12);
            assert!((p.z - s * s * s).abs() < 1e-12);
        }
    }

    #[test]
    fn conics_and_revolutions() {
        // A quarter circle as a conic with weight cos 45.
        let q = conic_arc(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_1_SQRT_2,
        )
        .unwrap();
        for t in [0.2, 0.5, 0.9] {
            assert!((at(&q, t).distance_to(Point3::new(0.0, 0.0, 0.0)) - 1.0).abs() < 1e-12);
        }
        // A segment off the z axis revolved 270 degrees: a cylinder band.
        let l = line(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 0.0, 3.0)).unwrap();
        let s = revolve(
            &l,
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            0.0,
            1.5 * PI,
        )
        .unwrap();
        for (u, v) in [(0.0, 0.0), (0.3, 0.4), (1.0, 1.0), (0.5, 0.77)] {
            let p = s.evaluate(Point2::new(u, v), 0).unwrap().point;
            assert!(((p.x * p.x + p.y * p.y).sqrt() - 2.0).abs() < 1e-12);
        }
        let end = s.evaluate(Point2::new(0.0, 1.0), 0).unwrap().point;
        assert!(end.distance_to(Point3::new(0.0, -2.0, 0.0)) < 1e-12);
        assert!(
            rotate(
                Point3::new(2.0, 0.0, 1.0),
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                PI / 2.0
            )
            .distance_to(Point3::new(0.0, 2.0, 1.0))
                < 1e-12
        );
    }

    #[test]
    fn ruled_and_extruded() {
        let a = line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)).unwrap();
        let b = conic_arc(
            Point3::new(0.0, 1.0, 1.0),
            Point3::new(0.5, 2.0, 1.0),
            Point3::new(1.0, 1.0, 1.0),
            1.0,
        )
        .unwrap();
        let s = ruled(&a, &b).unwrap();
        for u in [0.0, 0.3, 1.0] {
            let p0 = s.evaluate(Point2::new(u, 0.0), 0).unwrap().point;
            let p1 = s.evaluate(Point2::new(u, 1.0), 0).unwrap().point;
            assert!(p0.distance_to(at(&a, u)) < 1e-12);
            assert!(p1.distance_to(at(&b, u)) < 1e-12);
        }
        let e = extrude(&b, Vector3::new(0.0, 0.0, 2.0)).unwrap();
        let p = e.evaluate(Point2::new(0.5, 0.5), 0).unwrap().point;
        assert!(p.distance_to(at(&b, 0.5) + Vector3::new(0.0, 0.0, 1.0)) < 1e-12);
    }

    #[test]
    fn interpolation_and_approximation() {
        let pts: Vec<Point3> = (0..7)
            .map(|k| {
                let t = f64::from(k) / 6.0 * PI;
                Point3::new(t.cos(), t.sin(), 0.1 * t)
            })
            .collect();
        let params = chord_params(&pts);
        let c = interpolate(&pts, &params, 3).unwrap();
        for (p, t) in pts.iter().zip(&params) {
            assert!(at(&c, *t).distance_to(*p) < 1e-10);
        }
        let helix = |t: f64| Some(Point3::new(t.cos(), t.sin(), 0.1 * t));
        let a = approximate_curve(&helix, 0.0, 2.0 * PI, 1e-6).unwrap();
        let mid = at(&a, 0.37);
        assert!(((mid.x * mid.x + mid.y * mid.y).sqrt() - 1.0).abs() < 1e-5);
        let sph = |u: f64, v: f64| Some(Point3::new(u.cos() * v.cos(), u.sin() * v.cos(), v.sin()));
        let s = approximate_surface(&sph, (0.0, 1.0), (-0.5, 0.5), 1e-6).unwrap();
        let p = s.evaluate(Point2::new(0.41, 0.63), 0).unwrap().point;
        assert!((p.distance_to(Point3::new(0.0, 0.0, 0.0)) - 1.0).abs() < 1e-5);
        assert!(interpolate(&pts[..1], &params[..1], 3).is_err());
    }

    #[test]
    fn compatible_curves_share_knots() {
        let a = line(Point3::new(0.0, 0.0, 0.0), Point3::new(3.0, 0.0, 0.0)).unwrap();
        let pts: Vec<Point3> = (0..6)
            .map(|k| Point3::new(f64::from(k), 1.0, f64::from(k % 2)))
            .collect();
        let b = interpolate(&pts, &chord_params(&pts), 3).unwrap();
        let (a2, b2) = compatible(&a, &b).unwrap();
        assert_eq!(a2.knots(), b2.knots());
        assert_eq!(a2.degree(), 3);
        for t in [0.0, 0.25, 0.9] {
            assert!(at(&a2, t).distance_to(Point3::new(3.0 * t, 0.0, 0.0)) < 1e-12);
        }
    }
}
