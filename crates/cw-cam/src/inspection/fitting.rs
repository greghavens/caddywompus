//! Metrology fitting of probed points: the measured-point container, the damped least-squares
//! solver every fit shares, and the plane and circle-on-plane fits with their per-point
//! results.
//!
//! A measured point is a probe centre, the unit direction toward the outer material (the side
//! the probe came from) and the probe radius. Its contact point is `centre − r·n`, `n` being
//! the surface direction pointing to the probe-centre side.

use super::metrology::{FailureReason, FitStatistics, has_distinct_centres};
use cw_math::Point3;

/// Interface error raised when a measured point is refused.
pub const ERROR_BAD_POINT: i32 = 1002;
/// Interface error raised when a fit result is read before the fit succeeded.
pub const ERROR_NOT_FITTED: i32 = 1019;

/// Tolerance of the probe-radius set.
const RADIUS_TOLERANCE: f64 = 1e-7;

pub(crate) type V = [f64; 3];

pub(crate) fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(crate) fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(crate) fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub(crate) fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
/// The length of a 2D vector as the product computes it (square root of the sum of squares).
pub(crate) fn dist2(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}
pub(crate) fn len(a: V) -> f64 {
    dot(a, a).sqrt()
}
pub(crate) fn unit(a: V) -> V {
    let l = len(a);
    if l == 0.0 { a } else { scale(a, 1.0 / l) }
}
pub(crate) fn arr(p: Point3) -> V {
    [p.x, p.y, p.z]
}
#[cfg(test)]
pub(crate) fn pt(v: V) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

/// One probed point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredPoint {
    /// Probe centre.
    pub centre: Point3,
    /// Unit direction toward the outer material.
    pub direction: V,
    /// Probe radius.
    pub radius: f64,
}

/// The ordered measured points of a fit and the set of their distinct probe radii.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeasuredPoints {
    points: Vec<MeasuredPoint>,
    radii: Vec<f64>,
}

impl MeasuredPoints {
    /// An empty container.
    #[must_use]
    pub fn new() -> Self {
        MeasuredPoints::default()
    }

    /// The points in insertion order.
    #[must_use]
    pub fn points(&self) -> &[MeasuredPoint] {
        &self.points
    }

    /// Adds a point. The direction is divided by its length unless that is exactly 1.
    ///
    /// # Errors
    /// [`ERROR_BAD_POINT`] when the centre x is ±`f64::MAX`, the centre y or z is
    /// `f64::MAX`, the direction x is `-f64::MAX` or the radius is below 0.
    pub fn add(&mut self, centre: Point3, direction: V, radius: f64) -> Result<(), i32> {
        if centre.x == f64::MAX
            || centre.x == -f64::MAX
            || centre.y == f64::MAX
            || centre.z == f64::MAX
            || direction[0] == -f64::MAX
            || radius < 0.0
        {
            return Err(ERROR_BAD_POINT);
        }
        let l = len(direction);
        let direction = if l == 1.0 {
            direction
        } else {
            scale(direction, 1.0 / l)
        };
        self.points.push(MeasuredPoint {
            centre,
            direction,
            radius,
        });
        insert_radius(&mut self.radii, radius);
        Ok(())
    }

    /// Removes the point at `index` and rebuilds the radius set from the remaining points.
    pub fn remove(&mut self, index: usize) -> Option<MeasuredPoint> {
        if index >= self.points.len() {
            return None;
        }
        let p = self.points.remove(index);
        self.radii.clear();
        for q in &self.points {
            insert_radius(&mut self.radii, q.radius);
        }
        Some(p)
    }

    /// Removes every point.
    pub fn clear(&mut self) {
        self.points.clear();
        self.radii.clear();
    }

    /// Whether every point uses the same probe radius (fewer than two distinct radii, so an
    /// empty container counts as uniform).
    #[must_use]
    pub fn uses_uniform_probe_radius(&self) -> bool {
        self.radii.len() < 2
    }

    fn centres(&self) -> Vec<Point3> {
        self.points.iter().map(|p| p.centre).collect()
    }
}

/// Inserts into an ordered set whose order is `a < b` exactly when `a < b − 1e-7`: the radius
/// goes in unless the greatest stored radius not above it in that order is equivalent to it.
fn insert_radius(set: &mut Vec<f64>, r: f64) {
    let less = |a: f64, b: f64| a < b - RADIUS_TOLERANCE;
    let upper = set.partition_point(|&e| !less(r, e));
    if upper > 0 && !less(set[upper - 1], r) {
        return;
    }
    set.insert(upper, r);
}

/// Solves `a·x = b` by Cholesky, falling back to LU with partial pivoting. `None` when both
/// fail.
fn solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    cholesky_solve(a, b).or_else(|| lu_solve(a, b))
}

fn cholesky_solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if s <= 0.0 || s.is_nan() {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= l[i][k] * y[k];
        }
        y[i] = s / l[i][i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut s = y[i];
        for k in i + 1..n {
            s -= l[k][i] * x[k];
        }
        x[i] = s / l[i][i];
    }
    Some(x)
}

fn lu_solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let mut x: Vec<f64> = b.to_vec();
    for c in 0..n {
        let mut p = c;
        for r in c + 1..n {
            if m[r][c].abs() > m[p][c].abs() {
                p = r;
            }
        }
        if m[p][c] == 0.0 {
            return None;
        }
        m.swap(c, p);
        x.swap(c, p);
        for r in c + 1..n {
            let f = m[r][c] / m[c][c];
            for k in c..n {
                m[r][k] -= f * m[c][k];
            }
            x[r] -= f * x[c];
        }
    }
    for i in (0..n).rev() {
        let mut s = x[i];
        for k in i + 1..n {
            s -= m[i][k] * x[k];
        }
        x[i] = s / m[i][i];
    }
    Some(x)
}

/// A least-squares model: residuals, their Jacobian rows and the normalising step applied to
/// every trial.
pub(crate) trait Model {
    /// Number of residuals.
    fn residual_count(&self) -> usize;
    /// Residuals at `p`.
    fn residuals(&self, p: &[f64], out: &mut Vec<f64>);
    /// Jacobian rows at `p`, one per residual.
    fn jacobian(&self, p: &[f64], out: &mut Vec<Vec<f64>>);
    /// Normalises a trial.
    fn normalise(&self, _p: &mut [f64]) {}
}

fn cost(m: &dyn Model, p: &[f64], buf: &mut Vec<f64>) -> f64 {
    m.residuals(p, buf);
    buf.iter().map(|r| r * r).sum()
}

/// The shared damped least-squares (Levenberg–Marquardt) solver. Returns the final
/// parameters and the mean square cost taken at the start of the last outer iteration.
#[allow(clippy::cast_precision_loss)]
pub(crate) fn levenberg_marquardt(m: &dyn Model, start: &[f64]) -> (Vec<f64>, f64) {
    let n = start.len();
    let mut p = start.to_vec();
    let mut lambda = 1e-4;
    let mut last_s = f64::MAX;
    let mut r = Vec::new();
    let mut j = Vec::new();
    for _ in 0..500 {
        lambda *= 0.04;
        if lambda < 1e-10 {
            break;
        }
        m.residuals(&p, &mut r);
        m.jacobian(&p, &mut j);
        let mut a = vec![vec![0.0; n]; n];
        let mut g = vec![0.0; n];
        let mut s = 0.0;
        for (row, &ri) in j.iter().zip(&r) {
            for x in 0..n {
                g[x] -= row[x] * ri;
                for y in 0..n {
                    a[x][y] += row[x] * row[y];
                }
            }
            s += ri * ri;
        }
        last_s = s;
        let mut trial = p.clone();
        for _ in 0..50 {
            lambda *= 10.0;
            let mut damped = a.clone();
            for (k, row) in damped.iter_mut().enumerate() {
                row[k] = row[k] * (1.0 + lambda) + lambda;
            }
            let c = if let Some(d) = solve(&damped, &g) {
                for k in 0..n {
                    trial[k] = p[k] + d[k];
                }
                m.normalise(&mut trial);
                cost(m, &trial, &mut r)
            } else {
                f64::MAX
            };
            if c < s || lambda > 1e10 {
                break;
            }
        }
        if lambda > 1e10 {
            break;
        }
        p = trial;
    }
    (p, last_s / m.residual_count() as f64)
}

/// Eigenvalues and eigenvectors of a symmetric 3×3 matrix (cyclic Jacobi). Vectors are the
/// columns of the returned matrix, in the order of the values.
fn symmetric_eigen(mut a: [[f64; 3]; 3]) -> ([f64; 3], [V; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..64 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off == 0.0 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut() {
                let akp = row[p];
                let akq = row[q];
                row[p] = c * akp - s * akq;
                row[q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let apk = a[p][k];
                let aqk = a[q][k];
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for row in &mut v {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let vals = [a[0][0], a[1][1], a[2][2]];
    let cols = [
        [v[0][0], v[1][0], v[2][0]],
        [v[0][1], v[1][1], v[2][1]],
        [v[0][2], v[1][2], v[2][2]],
    ];
    (vals, cols)
}

/// The basic plane through points: the centroid, the right singular vector of the centred
/// points with the smallest singular value (the first minimum wins), and the RMS distance.
pub(crate) fn basic_plane(points: &[V]) -> (V, V, f64) {
    #[allow(clippy::cast_precision_loss)]
    let n = points.len() as f64;
    let mut c = [0.0; 3];
    for p in points {
        c = add(c, *p);
    }
    c = scale(c, 1.0 / n);
    let mut m = [[0.0; 3]; 3];
    for p in points {
        let d = sub(*p, c);
        for i in 0..3 {
            for k in 0..3 {
                m[i][k] += d[i] * d[k];
            }
        }
    }
    let (vals, vecs) = symmetric_eigen(m);
    let sv = vals.map(|v| v.max(0.0).sqrt());
    let mut best = 0;
    for k in 1..3 {
        if sv[k].abs() < sv[best].abs() {
            best = k;
        }
    }
    let normal = unit(vecs[best]);
    let ss: f64 = points
        .iter()
        .map(|p| {
            let d = dot(normal, sub(*p, c));
            d * d
        })
        .sum();
    (c, normal, (ss / n).sqrt())
}

/// A plane fit result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FittedPlane {
    /// A point of the surface plane.
    pub point: V,
    /// Unit normal, toward the outer material.
    pub normal: V,
    /// RMS of the fit.
    pub rms: f64,
}

struct ProbedPlane<'a> {
    centres: &'a [V],
    radii: &'a [f64],
    sigma: f64,
}

impl Model for ProbedPlane<'_> {
    fn residual_count(&self) -> usize {
        self.centres.len()
    }
    fn residuals(&self, p: &[f64], out: &mut Vec<f64>) {
        out.clear();
        let n = [p[1], p[2], p[3]];
        for (c, r) in self.centres.iter().zip(self.radii) {
            out.push(dot(n, *c) - p[0] - self.sigma * r);
        }
    }
    fn jacobian(&self, p: &[f64], out: &mut Vec<Vec<f64>>) {
        out.clear();
        let n = [p[1], p[2], p[3]];
        for c in self.centres {
            let nx = dot(n, *c);
            out.push(vec![
                -1.0,
                c[0] - nx * n[0],
                c[1] - nx * n[1],
                c[2] - nx * n[2],
            ]);
        }
    }
    fn normalise(&self, p: &mut [f64]) {
        let n = [p[1], p[2], p[3]];
        let l = len(n);
        let n = if l == 0.0 {
            [1.0, 0.0, 0.0]
        } else {
            scale(n, 1.0 / l)
        };
        p[1..4].copy_from_slice(&n);
    }
}

/// Fits a plane to measured points.
///
/// # Errors
/// [`FailureReason::TooFewPoints`] with fewer than 3 distinct centres;
/// [`FailureReason::SolverFailed`] when the mixed-radius branch cannot fit its basic plane.
pub fn fit_plane(points: &MeasuredPoints) -> Result<FittedPlane, FailureReason> {
    if !has_distinct_centres(&points.centres(), 3) {
        return Err(FailureReason::TooFewPoints);
    }
    let pts = points.points();
    let centres: Vec<V> = pts.iter().map(|p| arr(p.centre)).collect();
    let (c, mut n, rms) = basic_plane(&centres);
    if points.uses_uniform_probe_radius() {
        if dot(n, pts[0].direction) < 0.0 {
            n = scale(n, -1.0);
        }
        return Ok(FittedPlane {
            point: sub(c, scale(n, pts[0].radius)),
            normal: n,
            rms,
        });
    }
    if n.iter().any(|v| !v.is_finite()) {
        return Err(FailureReason::SolverFailed);
    }
    let s = pts.iter().fold([0.0; 3], |a, p| add(a, p.direction));
    let radii: Vec<f64> = pts.iter().map(|p| p.radius).collect();
    let start = [dot(c, n), n[0], n[1], n[2]];
    let run = |probed: bool| {
        let m = ProbedPlane {
            centres: &centres,
            radii: &radii,
            sigma: if probed { 1.0 } else { -1.0 },
        };
        levenberg_marquardt(&m, &start)
    };
    let (p, best) = if len(s) != 0.0 {
        run(dot(n, s) > 0.0)
    } else {
        let a = run(true);
        let b = run(false);
        if b.1 < a.1 { b } else { a }
    };
    let mut normal = unit([p[1], p[2], p[3]]);
    let point = sub(c, scale(normal, dot(normal, c) - p[0]));
    if dot(normal, s) < 0.0 {
        normal = scale(normal, -1.0);
    }
    Ok(FittedPlane {
        point,
        normal,
        rms: best.sqrt(),
    })
}

/// The 2D frame of a plane (origin, X, Y, Z = normal): X is world X with its normal part
/// removed (world Y when that is exactly zero), crossed with the normal.
pub(crate) fn plane_frame(origin: V, normal: V) -> (V, V, V, V) {
    let along = |w: V| sub(w, scale(normal, dot(w, normal)));
    let mut u = along([1.0, 0.0, 0.0]);
    if u == [0.0; 3] {
        u = along([0.0, 1.0, 0.0]);
    }
    let u = unit(u);
    let x = unit(cross(u, normal));
    let z = normal;
    let y = unit(cross(z, x));
    (origin, x, y, z)
}

pub(crate) fn to_2d(frame: &(V, V, V, V), p: V) -> [f64; 2] {
    let d = sub(p, frame.0);
    [dot(d, frame.1), dot(d, frame.2)]
}

pub(crate) fn from_2d(frame: &(V, V, V, V), p: [f64; 2]) -> V {
    add(frame.0, add(scale(frame.1, p[0]), scale(frame.2, p[1])))
}

/// The 2D circle model: `|p − C| + σ·r − R` (σ = 0 for the centre fit).
pub(crate) struct Circle2d<'a> {
    pub points: &'a [[f64; 2]],
    pub radii: &'a [f64],
    pub sigma: f64,
}

impl Model for Circle2d<'_> {
    fn residual_count(&self) -> usize {
        self.points.len()
    }
    fn residuals(&self, p: &[f64], out: &mut Vec<f64>) {
        out.clear();
        for (q, r) in self.points.iter().zip(self.radii) {
            let d = dist2(q[0] - p[0], q[1] - p[1]);
            out.push(d + self.sigma * r - p[2]);
        }
    }
    fn jacobian(&self, p: &[f64], out: &mut Vec<Vec<f64>>) {
        out.clear();
        for q in self.points {
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let d = dist2(dx, dy);
            if d <= 1e-7 {
                out.push(vec![0.0, 0.0, -1.0]);
            } else {
                out.push(vec![-dx / d, -dy / d, -1.0]);
            }
        }
    }
}

#[allow(clippy::cast_precision_loss)]
fn centroid_2d(points: &[[f64; 2]]) -> ([f64; 2], f64) {
    let n = points.len() as f64;
    let (sx, sy) = points
        .iter()
        .fold((0.0, 0.0), |(a, b), p| (a + p[0], b + p[1]));
    let c = [sx / n, sy / n];
    let mean = points
        .iter()
        .map(|p| dist2(p[0] - c[0], p[1] - c[1]))
        .sum::<f64>()
        / n;
    (c, mean)
}

/// The centre circle fit: starts at the centroid with the mean distance as radius. Returns
/// (centre, radius, mean square).
pub(crate) fn centre_circle_fit(points: &[[f64; 2]]) -> ([f64; 2], f64, f64) {
    let (c, mean) = centroid_2d(points);
    let zeros = vec![0.0; points.len()];
    let m = Circle2d {
        points,
        radii: &zeros,
        sigma: 0.0,
    };
    let (p, ms) = levenberg_marquardt(&m, &[c[0], c[1], mean]);
    ([p[0], p[1]], p[2], ms)
}

/// The random generator of the probed fits' restarts (the C runtime's linear congruential
/// generator): each draw is in [0, 1].
pub(crate) struct Lcg(u32);

impl Lcg {
    pub(crate) fn new() -> Self {
        Lcg(1)
    }
    pub(crate) fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(214_013).wrapping_add(2_531_011);
        f64::from((self.0 >> 16) & 0x7fff) / 32767.0
    }
}

/// The probed circle fit for one side (σ = +1 for side 1, −1 for side 0): ten restarts
/// around the centroid; the lowest RMS wins. Returns (centre, surface radius, RMS).
pub(crate) fn probed_circle_fit(
    points: &[[f64; 2]],
    radii: &[f64],
    sigma: f64,
) -> ([f64; 2], f64, f64) {
    let (c, mean) = centroid_2d(points);
    let rmax = radii.iter().fold(0.0_f64, |a, r| a.max(r.abs()));
    let range = rmax - -rmax;
    let m = Circle2d {
        points,
        radii,
        sigma,
    };
    let mut rng = Lcg::new();
    let mut best: Option<([f64; 2], f64, f64)> = None;
    for _ in 0..10 {
        let x0 = rng.next() * range + -rmax + c[0];
        let y0 = rng.next() * range + -rmax + c[1];
        let r0 = rng.next() * range + -rmax + mean;
        let r0 = if r0 <= 0.1 * mean { 0.1 * mean } else { r0 };
        let (p, ms) = levenberg_marquardt(&m, &[x0, y0, r0]);
        let rms = ms.sqrt();
        if rms < best.map_or(f64::MAX, |b| b.2) {
            best = Some(([p[0], p[1]], p[2], rms));
        }
    }
    best.unwrap_or((c, mean, f64::MAX))
}

/// A circle fit result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FittedCircle {
    /// Centre, on the reference plane.
    pub centre: V,
    /// The reference plane's normal.
    pub normal: V,
    /// Surface radius.
    pub radius: f64,
    /// RMS of the fit.
    pub rms: f64,
    /// Material side used: 0, 1, or 2 when it could not be inferred.
    pub material_side: i32,
}

/// The side inferred from point 0: 1 when its direction points back toward the fitted centre.
fn infer_side_2d(frame: &(V, V, V, V), p0: &MeasuredPoint, centre: [f64; 2]) -> i32 {
    let c = to_2d(frame, arr(p0.centre));
    let d = [dot(p0.direction, frame.1), dot(p0.direction, frame.2)];
    if d[0] * (c[0] - centre[0]) + d[1] * (c[1] - centre[1]) < 0.0 {
        1
    } else {
        0
    }
}

/// Fits a circle on the plane through `plane_point` with normal `plane_normal`. `side` is the
/// requested material side: 0, 1, or 2 to infer it from the first point.
///
/// # Errors
/// [`FailureReason::TooFewPoints`] with fewer than 3 distinct centres;
/// [`FailureReason::SolverFailed`] when the fit for the inferred side failed.
pub fn fit_circle(
    points: &MeasuredPoints,
    plane_point: V,
    plane_normal: V,
    side: i32,
) -> Result<FittedCircle, FailureReason> {
    if !has_distinct_centres(&points.centres(), 3) {
        return Err(FailureReason::TooFewPoints);
    }
    let pts = points.points();
    let frame = plane_frame(plane_point, plane_normal);
    let p2: Vec<[f64; 2]> = pts.iter().map(|p| to_2d(&frame, arr(p.centre))).collect();
    let result = |c: [f64; 2], radius: f64, rms: f64, s: i32| FittedCircle {
        centre: from_2d(&frame, c),
        normal: plane_normal,
        radius,
        rms,
        material_side: s,
    };
    if points.uses_uniform_probe_radius() {
        let (c, rc, ms) = centre_circle_fit(&p2);
        let s = if side == 2 {
            infer_side_2d(&frame, &pts[0], c)
        } else {
            side
        };
        let r0 = pts[0].radius;
        let radius = if s == 1 { rc + r0 } else { rc - r0 };
        return Ok(result(c, radius, ms.sqrt(), s));
    }
    let radii: Vec<f64> = pts.iter().map(|p| p.radius).collect();
    let s0 = (side != 1).then(|| probed_circle_fit(&p2, &radii, -1.0));
    let s1 = (side != 0).then(|| probed_circle_fit(&p2, &radii, 1.0));
    let pick = |s: i32| if s == 1 { s1 } else { s0 };
    if side != 2 {
        let (c, r, rms) = pick(side).ok_or(FailureReason::SolverFailed)?;
        return Ok(result(c, r, rms, side));
    }
    let chosen = match (s0, s1) {
        (Some(a), Some(b)) => Some(if a.2 < b.2 { a } else { b }),
        (a, b) => b.or(a),
    };
    let Some(ch) = chosen else {
        let (c, r, rms) = s0.ok_or(FailureReason::SolverFailed)?;
        return Ok(result(c, r, rms, 2));
    };
    let s = infer_side_2d(&frame, &pts[0], ch.0);
    let (c, r, rms) = pick(s).ok_or(FailureReason::SolverFailed)?;
    Ok(result(c, r, rms, s))
}

/// One point's result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointDeviation {
    /// Signed deviation: positive toward the outer material.
    pub deviation: f64,
    /// Contact point on the fitted surface.
    pub theoretical_contact: V,
    /// Contact point of the probe.
    pub actual_contact: V,
}

/// Per-point results of a plane fit.
#[must_use]
pub fn plane_deviations(points: &MeasuredPoints, plane: &FittedPlane) -> Vec<PointDeviation> {
    let n = plane.normal;
    points
        .points()
        .iter()
        .map(|p| {
            let c = arr(p.centre);
            let h = dot(n, sub(c, plane.point));
            PointDeviation {
                deviation: h - p.radius,
                theoretical_contact: sub(c, scale(n, h)),
                actual_contact: sub(c, scale(n, p.radius)),
            }
        })
        .collect()
}

/// The radial result of one point measured from `foot` along the radial vector `v`.
pub(crate) fn radial_deviation(foot: V, v: V, r: f64, radius: f64, side: i32) -> PointDeviation {
    let l = len(v);
    let u = if l == 0.0 {
        [0.0; 3]
    } else {
        scale(v, 1.0 / l)
    };
    let (shifted, sign) = if side == 0 {
        (sub(v, scale(u, r)), 1.0)
    } else {
        (add(v, scale(u, r)), -1.0)
    };
    let shifted = if l == 0.0 { v } else { shifted };
    let ls = len(shifted);
    PointDeviation {
        deviation: sign * (ls - radius),
        theoretical_contact: add(foot, scale(u, radius)),
        actual_contact: add(foot, scale(u, ls)),
    }
}

/// Per-point results of a circle fit, worked in the circle's plane (the height off the plane
/// is dropped).
#[must_use]
pub fn circle_deviations(points: &MeasuredPoints, circle: &FittedCircle) -> Vec<PointDeviation> {
    let n = circle.normal;
    points
        .points()
        .iter()
        .map(|p| {
            let c = arr(p.centre);
            let projected = sub(c, scale(n, dot(n, sub(c, circle.centre))));
            radial_deviation(
                circle.centre,
                sub(projected, circle.centre),
                p.radius,
                circle.radius,
                circle.material_side,
            )
        })
        .collect()
}

/// The statistics of per-point results.
#[must_use]
pub fn deviation_statistics(d: &[PointDeviation]) -> FitStatistics {
    let v: Vec<f64> = d.iter().map(|p| p.deviation).collect();
    FitStatistics::from_deviations(&v)
}

/// A fit outcome as the interface reads it: results only after success.
#[derive(Clone, Debug, PartialEq)]
pub struct FitOutcome<T> {
    outcome: Option<Result<T, FailureReason>>,
}

impl<T> Default for FitOutcome<T> {
    fn default() -> Self {
        FitOutcome { outcome: None }
    }
}

impl<T> FitOutcome<T> {
    /// Records a fit.
    pub fn set(&mut self, r: Result<T, FailureReason>) {
        self.outcome = Some(r);
    }

    /// The fitted entity.
    ///
    /// # Errors
    /// [`ERROR_NOT_FITTED`] before a successful fit.
    pub fn result(&self) -> Result<&T, i32> {
        match &self.outcome {
            Some(Ok(t)) => Ok(t),
            _ => Err(ERROR_NOT_FITTED),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn container(points: &[(V, V, f64)]) -> MeasuredPoints {
        let mut m = MeasuredPoints::new();
        for (c, d, r) in points {
            m.add(pt(*c), *d, *r).unwrap();
        }
        m
    }

    #[test]
    fn measured_points_refuse_bad_values_and_track_radii() {
        let mut m = MeasuredPoints::new();
        let z = [0.0, 0.0, 2.0];
        assert_eq!(m.add(Point3::new(f64::MAX, 0.0, 0.0), z, 1.0), Err(1002));
        assert_eq!(m.add(Point3::new(0.0, -f64::MAX, 0.0), z, 1.0), Ok(()));
        assert_eq!(m.add(Point3::new(0.0, 0.0, 0.0), z, -0.1), Err(1002));
        assert_eq!(m.points()[0].direction, [0.0, 0.0, 1.0]);
        assert!(m.uses_uniform_probe_radius());
        m.add(Point3::new(0.0, 0.0, 0.0), z, 1.0 + 0.6e-7).unwrap();
        assert!(m.uses_uniform_probe_radius());
        m.add(Point3::new(0.0, 0.0, 0.0), z, 1.0 + 1.2e-7).unwrap();
        assert!(!m.uses_uniform_probe_radius());
        m.remove(0);
        assert!(m.uses_uniform_probe_radius());
        m.clear();
        assert!(m.uses_uniform_probe_radius());
    }

    #[test]
    fn uniform_plane_is_offset_by_the_probe_radius() {
        let up = [0.0, 0.0, 1.0];
        let m = container(&[
            ([0.0, 0.0, 1.0], up, 0.5),
            ([1.0, 0.0, 1.0], up, 0.5),
            ([0.0, 1.0, 1.0], up, 0.5),
            ([1.0, 1.0, 1.0], up, 0.5),
        ]);
        let p = fit_plane(&m).unwrap();
        assert!((p.normal[2] - 1.0).abs() < 1e-12);
        assert!((p.point[2] - 0.5).abs() < 1e-12);
        let d = plane_deviations(&m, &p);
        assert!(d.iter().all(|x| x.deviation.abs() < 1e-12));
        assert!((d[0].actual_contact[2] - 0.5).abs() < 1e-12);
        let few = container(&[
            ([0.0; 3], up, 0.5),
            ([0.0; 3], up, 0.5),
            ([1.0, 0.0, 0.0], up, 0.5),
        ]);
        assert_eq!(fit_plane(&few), Err(FailureReason::TooFewPoints));
    }

    #[test]
    fn mixed_radius_plane_fits_the_surface() {
        let up = [0.0, 0.0, 1.0];
        let m = container(&[
            ([0.0, 0.0, 1.0], up, 1.0),
            ([2.0, 0.0, 0.5], up, 0.5),
            ([0.0, 2.0, 1.0], up, 1.0),
            ([2.0, 2.0, 0.5], up, 0.5),
        ]);
        let p = fit_plane(&m).unwrap();
        assert!((p.normal[2] - 1.0).abs() < 1e-9);
        assert!(p.point[2].abs() < 1e-9);
        assert!(p.rms < 1e-9);
    }

    #[test]
    fn circles_on_a_plane_infer_the_material_side() {
        // Probe inside a bore of radius 5 with a 1 mm probe: centres on radius 4, directions
        // toward the axis.
        let mut pts = Vec::new();
        for k in 0..8 {
            let a = f64::from(k) * std::f64::consts::FRAC_PI_4;
            pts.push((
                [4.0 * a.cos(), 4.0 * a.sin(), 3.0],
                [-a.cos(), -a.sin(), 0.0],
                1.0,
            ));
        }
        let m = container(&pts);
        let c = fit_circle(&m, [0.0; 3], [0.0, 0.0, 1.0], 2).unwrap();
        assert_eq!(c.material_side, 1);
        assert!((c.radius - 5.0).abs() < 1e-9);
        assert!(len(c.centre) < 1e-9);
        let d = circle_deviations(&m, &c);
        assert!(d.iter().all(|x| x.deviation.abs() < 1e-9));
        assert!((d[0].actual_contact[0] - 5.0).abs() < 1e-9);
        let mut out: FitOutcome<FittedCircle> = FitOutcome::default();
        assert_eq!(out.result(), Err(1019));
        out.set(Ok(c));
        assert!(out.result().is_ok());
    }

    #[test]
    fn the_restart_generator_is_the_c_runtime_sequence() {
        let mut g = Lcg::new();
        assert_eq!(g.next(), 41.0 / 32767.0);
        assert_eq!(g.next(), 18467.0 / 32767.0);
    }
}
