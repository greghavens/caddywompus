//! Intersections of lines and planes with NURBS geometry.
//!
//! NURBS curves are intersected through their Bézier decomposition: each knot span with
//! distinct knots gives one polynomial Bézier piece, and the intersection condition becomes a
//! polynomial root problem on that piece — the components of `(C − o) × d` for a line, the
//! plane residual `n·(C − o)·W` for a plane (the weight times the residual is a polynomial;
//! the weights are positive, so its roots are the curve's). Derivative roots are carried
//! alongside as tangency candidates (a tangency is a double root, which has no sign change),
//! and `accept` merges them. A piece that lies entirely inside the intersecting geometry is an
//! overlap: it contributes no points of its own, and the remaining pieces report their usual
//! points ([`OVERLAP_REPORTS_NOTHING`](crate::conventions::OVERLAP_REPORTS_NOTHING)).
//!
//! A line and a NURBS surface are intersected by contouring the two independent components of
//! `(S − o) × d` on a grid over the parameter range: marching squares gives the zero contour
//! of each component, their crossings seed a 2×2 Newton iteration on the cross-product system,
//! and a converged point is accepted when it lies on the line. A contained line makes the
//! Jacobian singular everywhere along it, so every seed is rejected and nothing is reported,
//! matching [`OVERLAP_REPORTS_NOTHING`](crate::conventions::OVERLAP_REPORTS_NOTHING); a
//! tangency is singular at its contact point and is not reported (UNCERTAIN item 41).

use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Point2, Point3, Vector3};
use cw_nurbs::{Homogeneous, NurbsCurve3};

use crate::conventions::INTERSECTION_TOLERANCE;
use crate::intersect::hits::PointHits;
use crate::intersect::line::LineRef;
use crate::intersect::solve::{Cand, Cands, accept, real_roots};
use crate::surface::{Plane, Surface};

const TOL: f64 = INTERSECTION_TOLERANCE;

/// Contour grid points per parameter direction of a line and NURBS surface.
const SURFACE_GRID_POINTS: usize = 33;

/// The Bézier decomposition of `c` with each piece's knot span `[lo, hi]`, in the order
/// [`NurbsCurve3::bezier_segments`] emits the polygons (which join the curve at its distinct
/// knots, so the spans are ascending and cover the parameter range once).
fn bezier_pieces(c: &NurbsCurve3) -> Vec<(f64, f64, Vec<Homogeneous>)> {
    let p = c.degree();
    let knots = c.knots();
    let mut spans = Vec::new();
    for span in p..c.control_points().len() {
        let (lo, hi) = (knots[span], knots[span + 1]);
        if lo < hi {
            spans.push((lo, hi));
        }
    }
    spans
        .into_iter()
        .zip(c.bezier_segments())
        .map(|((lo, hi), poly)| (lo, hi, poly))
        .collect()
}

/// The Cartesian point of a homogeneous Bézier polygon at local parameter `s` (de Casteljau).
fn eval_poly(poly: &[Homogeneous], s: f64) -> Point3 {
    let mut h: Vec<Homogeneous> = poly.to_vec();
    let os = 1.0 - s;
    for k in 1..h.len() {
        for i in 0..h.len() - k {
            h[i] = [
                h[i][0] * os + h[i + 1][0] * s,
                h[i][1] * os + h[i + 1][1] * s,
                h[i][2] * os + h[i + 1][2] * s,
                h[i][3] * os + h[i + 1][3] * s,
            ];
        }
    }
    let h0 = h[0];
    Point3::new(h0[0] / h0[3], h0[1] / h0[3], h0[2] / h0[3])
}

/// Power-basis coefficients (ascending) of the polynomial with the given Bernstein
/// coefficients.
fn bernstein_to_power(v: &[f64]) -> Vec<f64> {
    let p = v.len() - 1;
    let binomial = |n: usize, k: usize| -> f64 {
        let mut out = 1.0;
        for i in 0..k {
            out *= (n - i) as f64 / (i + 1) as f64;
        }
        out
    };
    let mut a = vec![0.0; p + 1];
    for i in 0..=p {
        let ci = binomial(p, i);
        for j in 0..=p - i {
            let sign = if j % 2 == 0 { 1.0 } else { -1.0 };
            a[i + j] += sign * ci * binomial(p - i, j) * v[i];
        }
    }
    a
}

/// The Bernstein coefficients of the derivative of the polynomial with the given Bernstein
/// coefficients.
fn bernstein_derivative(v: &[f64]) -> Vec<f64> {
    let p = v.len() - 1;
    (0..p).map(|i| p as f64 * (v[i + 1] - v[i])).collect()
}

/// Candidate line parameters where `line` meets the NURBS curve `c`, in the order they are
/// found. A piece of the curve lying on the line is an overlap and contributes nothing.
pub(crate) fn line_nurbs_curve(line: &LineRef, c: &NurbsCurve3, cands: &mut Cands) {
    let (o, d) = (line.origin, line.dir);
    let dd = d.length_squared();
    for (_, _, poly) in bezier_pieces(c) {
        // Bernstein coefficients of each component of (C − o) × d, weights included: a linear
        // functional of the homogeneous polygon, so the coefficients are the functional
        // applied to the control points.
        let mut comps: Vec<Vec<f64>> = Vec::with_capacity(3);
        let mut on_line = true;
        for comp in 0..3 {
            let v: Vec<f64> = poly
                .iter()
                .map(|h| {
                    let (x, y, z, w) = (h[0], h[1], h[2], h[3]);
                    match comp {
                        0 => (y - o.y * w) * d.z - (z - o.z * w) * d.y,
                        1 => (z - o.z * w) * d.x - (x - o.x * w) * d.z,
                        _ => (x - o.x * w) * d.y - (y - o.y * w) * d.x,
                    }
                })
                .collect();
            if v.iter().any(|&x| x.abs() > TOL) {
                on_line = false;
            }
            comps.push(v);
        }
        // A piece on the line is an overlap and contributes no candidates of its own (its
        // roots would be degenerate anyway).
        if on_line {
            continue;
        }
        for v in comps.iter() {
            // The roots of the piece and its derivative roots (tangencies), mapped from the
            // local Bézier parameter to a line parameter through the curve point.
            let power = bernstein_to_power(v);
            let dpower = bernstein_to_power(&bernstein_derivative(v));
            for s in &real_roots(&power, 0.0, 1.0) {
                let q = eval_poly(&poly, *s);
                cands.push(Cand {
                    t: (q - o).dot(d) / dd,
                    critical: false,
                });
            }
            for s in &real_roots(&dpower, 0.0, 1.0) {
                let q = eval_poly(&poly, *s);
                cands.push(Cand {
                    t: (q - o).dot(d) / dd,
                    critical: true,
                });
            }
        }
    }
}

/// Points where the plane meets the NURBS curve `c`, in ascending curve parameter. A piece of
/// the curve lying in the plane is an overlap and contributes no points of its own.
pub(crate) fn plane_nurbs_curve(plane: &Plane, c: &NurbsCurve3) -> PointHits {
    let (n, o) = (plane.unit_normal(), plane.origin());
    if n.is_zero_length() {
        return PointHits::new();
    }
    let mut cands = Cands::new();
    for (lo, hi, poly) in bezier_pieces(c) {
        // The plane residual times the weight: `n·(C − o)·W` is a polynomial of the piece
        // whose Bernstein coefficients are the functional applied to the control points.
        let v: Vec<f64> = poly
            .iter()
            .map(|h| {
                n.x * (h[0] - o.x * h[3]) + n.y * (h[1] - o.y * h[3]) + n.z * (h[2] - o.z * h[3])
            })
            .collect();
        if v.iter().all(|&x| x.abs() <= TOL) {
            // The piece lies in the plane: an overlap reports nothing.
            continue;
        }
        let power = bernstein_to_power(&v);
        let dpower = bernstein_to_power(&bernstein_derivative(&v));
        for s in &real_roots(&power, 0.0, 1.0) {
            cands.push(Cand {
                t: lo + *s * (hi - lo),
                critical: false,
            });
        }
        for s in &real_roots(&dpower, 0.0, 1.0) {
            cands.push(Cand {
                t: lo + *s * (hi - lo),
                critical: true,
            });
        }
    }
    // The candidates are curve parameters: accept on the plane residual and emit the curve
    // points in ascending curve parameter, deduplicated (a periodic or closed curve meets the
    // plane once at its seam, which two pieces can both propose).
    let params = accept(&mut cands, |t| match c.point_at(t) {
        Ok(q) => (n.dot(q - o)).abs(),
        Err(_) => f64::INFINITY,
    });
    let mut out = PointHits::new();
    for &t in params.iter() {
        if let Ok(q) = c.point_at(t)
            && !out.iter().any(|r| r.distance_to(q) <= TOL)
        {
            out.push(q);
        }
    }
    out
}

/// Components of `v × d`.
#[inline]
fn cross_comps(v: Vector3, d: Vector3) -> [f64; 3] {
    [
        v.y * d.z - v.z * d.y,
        v.z * d.x - v.x * d.z,
        v.x * d.y - v.y * d.x,
    ]
}

/// Sign of a sampled value with zeros counted as positive (the tracer's convention).
#[inline]
fn sign_of(x: f64) -> i32 {
    if x < 0.0 { -1 } else { 1 }
}

/// `n` points evenly spaced from `a` to `b`, inclusive.
fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| a + (b - a) * (i as f64) / (n - 1) as f64)
        .collect()
}

/// The zero contour of `grid` over the parameter grid, by marching squares with linear
/// interpolation: one segment per pair of edge crossings of a cell, saddles paired by the sign
/// at the cell centre (the tracer's rule).
fn contour_segments(grid: &[f64], us: &[f64], vs: &[f64]) -> Vec<(Point2, Point2)> {
    let nv = vs.len();
    let mut out = Vec::new();
    let g = |i: usize, j: usize| grid[i * nv + j];
    // The crossing of the edge from `fa` at parameter `a` to `fb` at parameter `b`.
    let cross = |fa: f64, fb: f64, a: f64, b: f64| a + (b - a) * fa / (fa - fb);
    for i in 0..us.len() - 1 {
        for j in 0..nv - 1 {
            let (f00, f10, f11, f01) = (g(i, j), g(i + 1, j), g(i + 1, j + 1), g(i, j + 1));
            // Bottom, right, top and left edge crossings of the cell.
            let bottom = (sign_of(f00) != sign_of(f10))
                .then(|| Point2::new(cross(f00, f10, us[i], us[i + 1]), vs[j]));
            let right = (sign_of(f10) != sign_of(f11))
                .then(|| Point2::new(us[i + 1], cross(f10, f11, vs[j], vs[j + 1])));
            let top = (sign_of(f01) != sign_of(f11))
                .then(|| Point2::new(cross(f01, f11, us[i], us[i + 1]), vs[j + 1]));
            let left = (sign_of(f00) != sign_of(f01))
                .then(|| Point2::new(us[i], cross(f00, f01, vs[j], vs[j + 1])));
            let present: Vec<Point2> = [bottom, right, top, left].into_iter().flatten().collect();
            match present.len() {
                2 => out.push((present[0], present[1])),
                4 => {
                    let (bottom, right, top, left) =
                        (bottom.unwrap(), right.unwrap(), top.unwrap(), left.unwrap());
                    let centre = 0.5 * (f00 + f10 + f11 + f01);
                    if sign_of(centre) == sign_of(f00) {
                        out.push((bottom, right));
                        out.push((top, left));
                    } else {
                        out.push((bottom, left));
                        out.push((top, right));
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// The crossing of the segments `a0a1` and `b0b1` (endpoints included), if any.
fn seg_intersect(a0: Point2, a1: Point2, b0: Point2, b1: Point2) -> Option<Point2> {
    let r = a1 - a0;
    let s = b1 - b0;
    let den = r.cross(s);
    if den.abs() < 1e-15 {
        return None;
    }
    let q = b0 - a0;
    let t = q.cross(s) / den;
    let u = q.cross(r) / den;
    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
        Some(a0 + r * t)
    } else {
        None
    }
}

/// Newton-polishes the seed `uv` onto the line through the surface, returning the surface
/// point when the iteration converges to a point on the line within tolerance.
///
/// The system is the two cross-product components with the largest minor of `d` (at a root of
/// both the third component vanishes too, the cross product being perpendicular to `d`). A
/// singular Jacobian — a tangency, or a contained line — rejects the seed.
fn newton_on_line(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    mut uv: Point2,
    ur: Interval,
    vr: Interval,
) -> Option<Point3> {
    let (o, d) = (line.origin, line.dir);
    for _ in 0..40 {
        let dd = surface.evaluate(uv, 1).ok()?;
        let f = cross_comps(dd.point - o, d);
        let fu = cross_comps(dd.du, d);
        let fv = cross_comps(dd.dv, d);
        let (fa, fb) = (f[axes.0], f[axes.1]);
        let (j00, j01, j10, j11) = (fu[axes.0], fv[axes.0], fu[axes.1], fv[axes.1]);
        let det = j00 * j11 - j01 * j10;
        if !det.is_finite() || det.abs() < 1e-30 {
            return None;
        }
        let step_u = (fb * j01 - fa * j11) / det;
        let step_v = (fa * j10 - fb * j00) / det;
        // Steps are clamped into the parameter range: a root on the boundary keeps the
        // iteration there instead of losing it to an out-of-range evaluation.
        let next = Point2::new(
            (uv.x + step_u).clamp(ur.start, ur.end),
            (uv.y + step_v).clamp(vr.start, vr.end),
        );
        if next.distance_to(uv) < 1e-15 {
            break;
        }
        uv = next;
    }
    let dd = surface.evaluate(uv, 1).ok()?;
    let w = dd.point - o;
    let along = w.dot(d);
    let off2 = w.length_squared() - along * along / d.length_squared();
    if off2 <= TOL * TOL {
        Some(dd.point)
    } else {
        None
    }
}

/// Points where `line` meets the NURBS surface, in ascending line parameter.
pub(crate) fn line_nurbs_surface(line: &LineRef, surface: &Surface) -> PointHits {
    let (o, d) = (line.origin, line.dir);
    // The two cross-product components with the largest minor of `d`: (x, y) has minor d.z,
    // (x, z) has −d.y and (y, z) has d.x.
    let axes = if d.z.abs() >= d.y.abs() && d.z.abs() >= d.x.abs() {
        (0, 1)
    } else if d.y.abs() >= d.x.abs() {
        (0, 2)
    } else {
        (1, 2)
    };
    let ur = surface.u_range();
    let vr = surface.v_range();
    let us = linspace(ur.start, ur.end, SURFACE_GRID_POINTS);
    let vs = linspace(vr.start, vr.end, SURFACE_GRID_POINTS);
    let nv = vs.len();
    let mut ga = vec![0.0; us.len() * nv];
    let mut gb = vec![0.0; us.len() * nv];
    for (i, &u) in us.iter().enumerate() {
        for (j, &v) in vs.iter().enumerate() {
            let Ok(dd) = surface.evaluate(Point2::new(u, v), 0) else {
                return PointHits::new();
            };
            let c = cross_comps(dd.point - o, d);
            ga[i * nv + j] = c[axes.0];
            gb[i * nv + j] = c[axes.1];
        }
    }
    let segs_a = contour_segments(&ga, &us, &vs);
    let segs_b = contour_segments(&gb, &us, &vs);
    // Contour crossings seed the Newton iteration; converged points on the line are kept.
    let mut hits: Vec<(f64, Point3)> = Vec::new();
    for &(a0, a1) in segs_a.iter() {
        for &(b0, b1) in segs_b.iter() {
            if let Some(uv) = seg_intersect(a0, a1, b0, b1)
                && let Some(p) = newton_on_line(surface, line, axes, uv, ur, vr)
            {
                let t = (p - o).dot(d) / d.length_squared();
                if line.point_in_range(t).is_some() {
                    hits.push((t, p));
                }
            }
        }
    }
    hits.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = PointHits::new();
    for &(t, _) in hits.iter() {
        if let Some(q) = line.point_in_range(t)
            && !out.as_slice().iter().any(|r| r.distance_to(q) <= TOL)
        {
            out.push(q);
        }
    }
    out
}
