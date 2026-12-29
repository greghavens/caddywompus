//! The circles, arcs and lines a flattening export writes in place of projected spline
//! edges.
//!
//! When a drawing is flattened for a DXF export without "Export Splines As Splines", or for
//! a simplified DWG, each spline edge of an orthographic view is first tried as a circle or
//! an arc in the view plane: eight evenly spaced points are fitted with a circle and must
//! all lie within a thousandth of its radius of it; then the points at every knot are
//! fitted and the evenly spaced points checked again, and the arc is the span of angles the
//! points at the knots sweep. An edge that fails the first test is tried as a straight
//! line: a planar edge whose plane holds the line of sight, whose projected control points
//! all lie on the line through the first and the last. Anything else stays a spline.
//!
//! Every test and tolerance follows the reference geometry library: the plane through a
//! set of points, the least-squares circle with its scaling and its singular-value cut,
//! the arbitrary perpendicular, and the search for a point where a curve doubling back in
//! projection turns.

use cw_geom::NurbsCurve3;
use cw_math::Point3;

use crate::geometry2d::ViewGeometry;
use crate::projection::ViewFrame;

type V3 = [f64; 3];

/// The kernel's absolute resolution (model units).
const RESABS: f64 = 1e-6;
/// The kernel's angular resolution.
const RESNOR: f64 = 1e-10;
/// The kernel's fitting tolerance.
const RESFIT: f64 = 1e-3;
/// The kernel's machine resolution.
const RESMCH: f64 = 1e-11;
/// The geometry library's default point tolerance.
const GE_POINT: f64 = 1e-10;
/// The geometry library's default vector tolerance.
const GE_VECTOR: f64 = 1e-12;
/// The plane tolerance the circle fit asks for.
const CIRCLE_PLANE_TOL: f64 = 1e-6;

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn len(a: V3) -> f64 {
    (a[1] * a[1] + a[0] * a[0] + a[2] * a[2]).sqrt()
}

/// The library's normalisation: a vector longer than the vector tolerance is divided by its
/// length, a shorter one is kept as it is.
fn normalize(a: V3) -> V3 {
    let l = len(a);
    if l > GE_VECTOR { scale(a, 1.0 / l) } else { a }
}

fn v3(p: Point3) -> V3 {
    [p.x, p.y, p.z]
}

fn p3(a: V3) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

/// The library's arbitrary perpendicular (the arbitrary-axis rule), normalised.
fn perp(v: V3) -> V3 {
    let lim = 0.015625;
    let mut w = if v[0].abs() >= lim || v[1].abs() >= lim {
        [-v[1], v[0], 0.0]
    } else {
        [v[2], 0.0, -v[0]]
    };
    if len(w) <= GE_VECTOR {
        w = [-v[1], v[0], 0.0];
    }
    normalize(w)
}

/// A plane given by a point and a normal, with the axes the library gives such a plane:
/// the first the normal's perpendicular, the second the normal across it.
#[derive(Clone, Copy, Debug)]
struct Plane {
    origin: V3,
    normal: V3,
    u: V3,
    v: V3,
}

impl Plane {
    fn new(origin: V3, normal: V3) -> Self {
        let u = perp(normal);
        let v = normalize(cross(normal, u));
        Self {
            origin,
            normal,
            u,
            v,
        }
    }

    fn in_plane(&self, p: V3) -> (f64, f64) {
        let d = sub(p, self.origin);
        (dot(d, self.u), dot(d, self.v))
    }

    fn out_of_plane(&self, x: f64, y: f64) -> V3 {
        add(self.origin, add(scale(self.u, x), scale(self.v, y)))
    }
}

/// The pair of points furthest apart along the axis on which the points spread most, and
/// whether that spread reaches `tol`.
fn extreme_pair(points: &[V3], tol: f64) -> Option<(usize, usize)> {
    if points.len() < 2 {
        return None;
    }
    let mut best = -1.0;
    let mut pair = (0, 0);
    for k in 0..3 {
        let (mut lo, mut hi) = (points[0][k], points[0][k]);
        let (mut ilo, mut ihi) = (0, 0);
        for (i, p) in points.iter().enumerate().skip(1) {
            let x = p[k];
            if x < lo {
                lo = x;
                ilo = i;
            } else if hi < x {
                hi = x;
                ihi = i;
            }
        }
        if best < hi - lo {
            best = hi - lo;
            pair = (ilo, ihi);
        }
    }
    (tol <= best).then_some(pair)
}

fn is_equal_vector(a: V3, b: V3) -> bool {
    len(sub(a, b)) <= GE_VECTOR
}

/// The library's plane through a set of points within `tol`: `None` when the points do not
/// spread `tol` along any axis, or (with `check`) when one lies further than `tol` from the
/// plane found through the extreme pair and the point furthest from their line.
fn plane_from_points(points: &[V3], tol: f64, check: bool) -> Option<Plane> {
    let z = [0.0, 0.0, 1.0];
    match points.len() {
        0 => return None,
        1 => return Some(Plane::new(points[0], z)),
        2 if len(sub(points[0], points[1])) <= GE_POINT => return Some(Plane::new(points[0], z)),
        2 => {
            let d = normalize(sub(points[1], points[0]));
            return Some(Plane::new(points[0], cross(d, perp(d))));
        }
        _ => {}
    }
    let (ia, ib) = extreme_pair(points, tol)?;
    let (a, b) = (points[ia], points[ib]);
    if len(sub(a, b)) <= GE_POINT {
        return Some(Plane::new(a, z));
    }
    let dir = normalize(sub(b, a));
    let mut best = -1.0;
    let mut third = 0;
    let mut sum = [0.0; 3];
    for (i, p) in points.iter().enumerate() {
        sum = [sum[0] + p[0], sum[1] + p[1], sum[2] + p[2]];
        if i != ia && i != ib {
            let c = cross(dir, sub(*p, a));
            let m = c[1] * c[1] + c[0] * c[0] + c[2] * c[2];
            if best < m {
                third = i;
                best = m;
            }
        }
    }
    let line_plane = || Plane::new(a, cross(dir, perp(dir)));
    if best < tol * tol {
        return Some(line_plane());
    }
    let count = points.len() as f64;
    let centroid = [sum[0] / count, sum[1] / count, sum[2] / count];
    let c = points[third];
    let ea = normalize(sub(a, c));
    let eb = normalize(sub(b, c));
    let mut n = normalize(cross(ea, eb));
    if (len(n) - 1.0).abs() > GE_VECTOR {
        return Some(line_plane());
    }
    let negative_axes = [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]];
    if negative_axes.iter().any(|axis| is_equal_vector(n, *axis)) {
        n = scale(n, -1.0);
    }
    if check {
        let at = n[1] * centroid[1] + n[0] * centroid[0] + n[2] * centroid[2];
        for (i, p) in points.iter().enumerate() {
            if i != ia && i != ib && i != third {
                let d = n[1] * p[1] + n[0] * p[0] + n[2] * p[2] + -at;
                if tol < d.abs() {
                    return None;
                }
            }
        }
    }
    Some(Plane::new(centroid, n))
}

/// The minimum-norm least-squares solution of `a·x = b` (`a` is `rows × 3`), singular
/// values at most `rcond` times the largest taken as zero.
fn min_norm_least_squares(a: &[[f64; 3]], b: &[f64], rcond: f64) -> Option<[f64; 3]> {
    // one-sided Jacobi: rotate the columns of `a` until they are orthogonal, keeping the
    // rotations in `v`; the column lengths are then the singular values
    let mut u: Vec<[f64; 3]> = a.to_vec();
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..60 {
        let mut rotated = false;
        for p in 0..3 {
            for q in p + 1..3 {
                let (mut alpha, mut beta, mut gamma) = (0.0, 0.0, 0.0);
                for row in &u {
                    alpha += row[p] * row[p];
                    beta += row[q] * row[q];
                    gamma += row[p] * row[q];
                }
                if gamma.abs() <= f64::EPSILON * (alpha * beta).sqrt() || gamma == 0.0 {
                    continue;
                }
                rotated = true;
                let zeta = (beta - alpha) / (2.0 * gamma);
                let t = zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt());
                let t = if zeta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = c * t;
                for row in &mut u {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
                for row in &mut v {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
            }
        }
        if !rotated {
            break;
        }
    }
    let sigma: [f64; 3] =
        std::array::from_fn(|j| u.iter().map(|r| r[j] * r[j]).sum::<f64>().sqrt());
    let largest = sigma.iter().copied().fold(0.0, f64::max);
    if largest.is_nan() || largest <= 0.0 {
        return None;
    }
    let mut x = [0.0; 3];
    for j in 0..3 {
        if sigma[j] <= rcond * largest {
            continue;
        }
        // (uᵀ b) / σ², u here being the unnormalised column σ·û
        let ub: f64 = u.iter().zip(b).map(|(r, bi)| r[j] * bi).sum();
        let coef = ub / (sigma[j] * sigma[j]);
        for (i, xi) in x.iter_mut().enumerate() {
            *xi += v[i][j] * coef;
        }
    }
    x.iter().all(|c| c.is_finite()).then_some(x)
}

/// The library's least-squares circle through points of a plane: the points are centred
/// on their extent and scaled by its larger half, and the circle `x² + y² − 2ax − 2by + c`
/// fitted algebraically.
fn fit_circle_2d(points: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    if points.len() < 3 {
        return None;
    }
    let (mut xmin, mut xmax, mut ymin, mut ymax) = (f64::MAX, -f64::MAX, f64::MAX, -f64::MAX);
    for &(x, y) in points {
        xmax = if x <= xmax { xmax } else { x };
        xmin = if xmin <= x { xmin } else { x };
        ymax = if y <= ymax { ymax } else { y };
        ymin = if ymin <= y { ymin } else { y };
    }
    let (wx, wy) = (xmax - xmin, ymax - ymin);
    let half = if wy < wx { wx * 0.5 } else { wy * 0.5 };
    if half <= f64::EPSILON {
        return None;
    }
    let mx = wx * 0.5 + xmin;
    let my = wy * 0.5 + ymin;
    let mut rows = Vec::with_capacity(points.len());
    let mut rhs = Vec::with_capacity(points.len());
    for &(x, y) in points {
        let u = (x - mx) / half;
        let v = (y - my) / half;
        rows.push([u * -2.0, v * -2.0, 1.0]);
        rhs.push(-u * u - v * v);
    }
    let s = min_norm_least_squares(&rows, &rhs, RESFIT)?;
    let cx = half * s[0] + mx;
    let cy = half * s[1] + my;
    let r2 = (s[0] * s[0] + s[1] * s[1]) - s[2];
    (0.0 < r2).then(|| (cx, cy, r2.sqrt() * half))
}

/// A circle (or an arc of it) in space: centre, plane normal, radius, and the reference
/// direction its angles are measured from.
#[derive(Clone, Copy, Debug)]
struct Circle3 {
    center: V3,
    normal: V3,
    radius: f64,
    reference: V3,
}

impl Circle3 {
    fn new(center: V3, normal: V3, radius: f64) -> Self {
        Self {
            center,
            normal,
            radius,
            reference: perp(normal),
        }
    }

    /// The angle of a point about the circle, in `[0, 2π)`.
    fn angle_of(&self, p: V3) -> f64 {
        let d = sub(p, self.center);
        let side = cross(self.normal, self.reference);
        let a = dot(d, side).atan2(dot(d, self.reference));
        if a < 0.0 {
            a + std::f64::consts::TAU
        } else {
            a
        }
    }

    fn point_at(&self, angle: f64) -> V3 {
        let side = cross(self.normal, self.reference);
        add(
            self.center,
            add(
                scale(self.reference, self.radius * angle.cos()),
                scale(side, self.radius * angle.sin()),
            ),
        )
    }
}

/// The library's circle through points in space: the plane through them (within 10⁻⁶),
/// then the circle fitted in that plane.
fn fit_circle_3d(points: &[V3]) -> Option<Circle3> {
    let plane = plane_from_points(points, CIRCLE_PLANE_TOL, true)?;
    let flat: Vec<(f64, f64)> = points.iter().map(|p| plane.in_plane(*p)).collect();
    let (cx, cy, r) = fit_circle_2d(&flat)?;
    Some(Circle3::new(plane.out_of_plane(cx, cy), plane.normal, r))
}

/// The projection of a point along the line of sight onto the view plane through the
/// model origin.
fn onto_view(p: V3, n: V3) -> V3 {
    sub(p, scale(n, dot(p, n)))
}

fn wrap(d: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    if d > PI {
        d - TAU
    } else if d < -PI {
        d + TAU
    } else {
        d
    }
}

/// Moves `t` by Newton steps toward a parameter where the curve, seen in the view plane,
/// stops moving (where its projection doubles back); `true`, with `t` moved, when the
/// projected speed there is below the fitting tolerance.
fn find_turn(curve: &NurbsCurve3, view: &Plane, t: &mut f64) -> bool {
    let knots = curve.knots();
    let (lo, hi) = (knots[0], knots[knots.len() - 1]);
    let mut x = *t;
    let mut speed = 1000.0;
    let mut last = f64::MAX;
    let mut steps = 0;
    if RESABS < speed {
        loop {
            if steps >= 25 || last < speed || x < lo || hi < x {
                break;
            }
            let d = curve.eval_at(x, 2);
            let d1 = [dot(d[1], view.u), dot(d[1], view.v)];
            last = speed;
            speed = (d1[1] * d1[1] + d1[0] * d1[0] + 0.0 * 0.0).sqrt();
            let d2x = dot(d[2], view.u);
            if d2x.abs() < RESABS || d1[0].abs() < RESABS {
                break;
            }
            x -= d1[0] / d2x;
            steps += 1;
            if speed <= RESABS {
                break;
            }
        }
    }
    let found = speed < RESFIT;
    if found {
        *t = x;
    }
    found
}

/// The fitted arc: the circle and its angle span (`None` span for the whole circle).
#[derive(Clone, Copy, Debug)]
struct FittedArc {
    circle: Circle3,
    span: Option<(f64, f64)>,
}

/// The library's circle-or-arc fit of a spline seen along `view.normal`: `count` evenly
/// spaced points, or (with `at_knots`) the points at every knot, fitted with a circle; the
/// evenly spaced points must lie within a thousandth of its radius of it.
fn fit_circle_or_arc(
    curve: &NurbsCurve3,
    view: &Plane,
    count: usize,
    at_knots: bool,
) -> Option<FittedArc> {
    let knots = curve.knots();
    let n = if at_knots { knots.len() } else { count };
    if n == 0 {
        return None;
    }
    let first = knots[0];
    let step = (knots[knots.len() - 1] - first) / (n as f64 - 1.0);
    let at = |t: f64| onto_view(curve.eval_at(t, 0)[0], view.normal);
    let mut params = Vec::with_capacity(n);
    let mut fitted = Vec::with_capacity(n);
    let mut checked = Vec::with_capacity(n);
    for i in 0..n {
        let even = i as f64 * step + first;
        let t = if at_knots {
            knots.get(i).copied()?
        } else {
            even
        };
        params.push(t);
        let p = at(t);
        fitted.push(p);
        checked.push(if at_knots { at(even) } else { p });
    }
    let circle = fit_circle_3d(&fitted)?;
    let r = circle.radius;
    if checked
        .iter()
        .any(|p| r * 0.001 < (len(sub(*p, circle.center)) - r).abs())
    {
        return None;
    }
    if n < knots.len() {
        return Some(FittedArc { circle, span: None });
    }
    let base = circle.angle_of(checked[0]);
    let (mut sum, mut top, mut bottom) = (0.0, 0.0, 0.0);
    let mut turn = 0.0;
    let mut previous = base;
    for i in 1..n {
        let a = circle.angle_of(fitted[i]);
        let d = wrap(a - previous);
        sum += d;
        let refine = |found: &mut f64| {
            let mut t = params[i - 1];
            if find_turn(curve, view, &mut t) {
                let e = wrap(circle.angle_of(at(t)) - previous);
                *found = (sum - d) + e;
                true
            } else {
                false
            }
        };
        if d > 0.0 {
            if sum > 0.0 && top <= sum {
                top = sum;
            }
            if turn < 0.0 {
                let mut e = 0.0;
                if refine(&mut e) && e <= bottom {
                    bottom = e;
                }
            }
        } else if d < 0.0 {
            if sum < 0.0 && sum <= bottom {
                bottom = sum;
            }
            if turn > 0.0 {
                let mut e = 0.0;
                if refine(&mut e) && top <= e {
                    top = e;
                }
            }
        }
        if 6.283184307179586 < top - bottom {
            return Some(FittedArc { circle, span: None });
        }
        if 1e-6 <= d || d <= -1e-6 {
            turn = d;
        }
        previous = a;
    }
    Some(FittedArc {
        circle,
        span: Some((bottom + base, top + base)),
    })
}

/// The library's straight-line fit of a spline seen along `view.normal`: a planar spline
/// (its control points on a plane within the absolute resolution) whose plane holds the
/// line of sight, and whose projected control points all lie, within the machine
/// resolution, on the line through the first and the last; the line runs between those.
fn fit_line(curve: &NurbsCurve3, view: &Plane) -> Option<(V3, V3)> {
    let points: Vec<V3> = curve.control_points().into_iter().map(v3).collect();
    let plane = plane_from_points(&points, RESABS, true)?;
    let (a, b) = (normalize(plane.normal), normalize(view.normal));
    if (b[1] * a[1] + b[0] * a[0] + b[2] * a[2]).abs() > RESNOR {
        return None;
    }
    let flat: Vec<V3> = points.iter().map(|p| onto_view(*p, view.normal)).collect();
    let (start, end) = (flat[0], flat[flat.len() - 1]);
    if len(sub(end, start)) <= RESMCH {
        return None;
    }
    let dir = normalize(sub(end, start));
    for q in &flat[1..flat.len() - 1] {
        let t =
            (q[0] - start[0]) * dir[0] + (q[1] - start[1]) * dir[1] + (q[2] - start[2]) * dir[2];
        let r = [
            q[0] - (t * dir[0] + start[0]),
            q[1] - (t * dir[1] + start[1]),
            q[2] - (t * dir[2] + start[2]),
        ];
        if r.iter().any(|c| RESMCH < *c || *c < -RESMCH)
            || RESMCH * RESMCH < r[1] * r[1] + r[0] * r[0] + r[2] * r[2]
        {
            return None;
        }
    }
    Some((start, end))
}

/// The piece of a spline between two of its parameters, as a curve of its own (clamped at
/// both ends, keeping its parameters).
pub(crate) fn piece(curve: &NurbsCurve3, t0: f64, t1: f64) -> NurbsCurve3 {
    let (a, b) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    let mut c = curve.clone();
    if let Ok((_, after)) = c.split_at(a) {
        c = after;
    }
    if let Ok((before, _)) = c.split_at(b) {
        c = before;
    }
    c
}

/// What a flattening export writes for the piece `t0..t1` of a spline edge of an
/// orthographic view seen through `frame`: a circle, an arc or a line in view coordinates,
/// or `None` when the piece stays a spline.
#[must_use]
pub(crate) fn flattened(
    curve: &NurbsCurve3,
    t0: f64,
    t1: f64,
    frame: &ViewFrame,
) -> Option<ViewGeometry> {
    let curve = piece(curve, t0, t1);
    let view = Plane::new([0.0; 3], [frame.z.x, frame.z.y, frame.z.z]);
    let to_2d = |p: V3| frame.project(p3(p));
    if fit_circle_or_arc(&curve, &view, 8, false).is_some() {
        let arc = fit_circle_or_arc(&curve, &view, 32, true)?;
        let c = arc.circle;
        let center = to_2d(c.center);
        let Some((s, e)) = arc.span else {
            return Some(ViewGeometry::Circle {
                center,
                radius: c.radius,
            });
        };
        let sweep = e - s;
        if sweep.is_nan() || sweep <= 0.0 {
            return None;
        }
        // the arc runs counter-clockwise about its own normal; on the sheet it runs
        // counter-clockwise from whichever end that normal makes first
        let toward_viewer = dot(c.normal, [frame.z.x, frame.z.y, frame.z.z]) > 0.0;
        let from = to_2d(c.point_at(if toward_viewer { s } else { e }));
        let start_angle = (from.y - center.y).atan2(from.x - center.x);
        return Some(ViewGeometry::Arc {
            center,
            radius: c.radius,
            start_angle,
            end_angle: start_angle + sweep,
        });
    }
    let (a, b) = fit_line(&curve, &view)?;
    Some(ViewGeometry::Line {
        start: to_2d(a),
        end: to_2d(b),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Vector3;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

    fn top() -> ViewFrame {
        ViewFrame::new(Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)).unwrap()
    }

    fn front() -> ViewFrame {
        ViewFrame::new(Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0)).unwrap()
    }

    /// The half circle of radius 2 about (1, 1, 0) in the XY plane, from +x through +y to
    /// -x, as an exact rational spline of two quarters.
    fn half() -> NurbsCurve3 {
        let w = FRAC_1_SQRT_2;
        let cps = [
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(3.0, 3.0, 0.0),
            Point3::new(1.0, 3.0, 0.0),
            Point3::new(-1.0, 3.0, 0.0),
            Point3::new(-1.0, 1.0, 0.0),
        ];
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0];
        NurbsCurve3::create_rational(&cps, 2, &knots, &[1.0, w, 1.0, w, 1.0], false).unwrap()
    }

    /// The first quarter of [`half`] as a single span.
    fn quarter() -> NurbsCurve3 {
        let cps = [
            Point3::new(3.0, 1.0, 0.0),
            Point3::new(3.0, 3.0, 0.0),
            Point3::new(1.0, 3.0, 0.0),
        ];
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        NurbsCurve3::create_rational(&cps, 2, &knots, &[1.0, FRAC_1_SQRT_2, 1.0], false).unwrap()
    }

    /// The whole circle of radius 1 about the origin in the XY plane, as an exact rational
    /// spline of four quarters.
    fn circle() -> NurbsCurve3 {
        let w = FRAC_1_SQRT_2;
        let cps = [
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(-1.0, 1.0, 0.0),
            Point3::new(-1.0, 0.0, 0.0),
            Point3::new(-1.0, -1.0, 0.0),
            Point3::new(0.0, -1.0, 0.0),
            Point3::new(1.0, -1.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
        ];
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0];
        let weights = [1.0, w, 1.0, w, 1.0, w, 1.0, w, 1.0];
        NurbsCurve3::create_rational(&cps, 2, &knots, &weights, false).unwrap()
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn a_round_spline_seen_face_on_is_written_as_its_arc() {
        let g = flattened(&half(), 0.0, 2.0, &top()).expect("an arc");
        let ViewGeometry::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } = g
        else {
            panic!("{g:?}")
        };
        assert!(close(center.x, 1.0) && close(center.y, 1.0), "{center:?}");
        assert!(close(radius, 2.0), "{radius}");
        assert!(close(start_angle, 0.0) && close(end_angle - start_angle, 2.0 * FRAC_PI_2));
    }

    #[test]
    fn a_round_spline_seen_from_behind_runs_the_other_way_on_the_sheet() {
        // from below, +x stays screen right and +y becomes screen down: the half circle
        // sweeps from screen angle pi to 2 pi
        let below =
            ViewFrame::new(Vector3::new(1.0, 0.0, 0.0), Vector3::new(0.0, -1.0, 0.0)).unwrap();
        let g = flattened(&half(), 0.0, 2.0, &below).expect("an arc");
        let ViewGeometry::Arc {
            center,
            start_angle,
            end_angle,
            ..
        } = g
        else {
            panic!("{g:?}")
        };
        assert!(close(center.x, 1.0) && close(center.y, -1.0), "{center:?}");
        let from = start_angle.rem_euclid(2.0 * std::f64::consts::PI);
        assert!(close(from, 2.0 * FRAC_PI_2), "{start_angle}");
        assert!(close(end_angle - start_angle, 2.0 * FRAC_PI_2));
    }

    #[test]
    fn a_single_span_spline_has_too_few_knot_points_to_fit() {
        // its knots give only its two ends, which no circle is fitted through, and it
        // is not straight: it stays a spline
        assert!(flattened(&quarter(), 0.0, 1.0, &top()).is_none());
    }

    #[test]
    fn a_closed_round_spline_is_written_as_a_circle() {
        let g = flattened(&circle(), 0.0, 4.0, &top()).expect("a circle");
        let ViewGeometry::Circle { center, radius } = g else {
            panic!("{g:?}")
        };
        assert!(close(center.x, 0.0) && close(center.y, 0.0) && close(radius, 1.0));
    }

    #[test]
    fn a_planar_spline_seen_edge_on_is_written_as_a_line() {
        // the XY half circle seen from the front lies along the view's x axis
        let g = flattened(&half(), 0.0, 2.0, &front()).expect("a line");
        let ViewGeometry::Line { start, end } = g else {
            panic!("{g:?}")
        };
        let (lo, hi) = (start.x.min(end.x), start.x.max(end.x));
        assert!(close(lo, -1.0) && close(hi, 3.0), "{start:?} {end:?}");
        assert!(close(start.y, 0.0) && close(end.y, 0.0));
    }

    #[test]
    fn a_free_form_spline_stays_a_spline() {
        let cps = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(2.0, -1.0, 0.0),
            Point3::new(4.0, 0.5, 0.0),
        ];
        let c = NurbsCurve3::create_non_rational(
            &cps,
            3,
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            false,
        )
        .unwrap();
        assert!(flattened(&c, 0.0, 1.0, &top()).is_none());
    }

    #[test]
    fn the_perpendicular_follows_the_arbitrary_axis_rule() {
        // a vector off the z axis turns about z; one near it turns about y
        assert_eq!(perp([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
        assert_eq!(perp([0.0, 0.0, 1.0]), [1.0, 0.0, 0.0]);
        assert_eq!(perp([0.01, 0.0, 1.0]), normalize([1.0, 0.0, -0.01]));
    }
}
