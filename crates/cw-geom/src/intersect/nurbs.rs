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
//! A line and a NURBS surface are intersected by knot-span subdivision: the parameter domain
//! is split into knot-span cells, each component of `(S − o) × d` is bounded over a cell by
//! the convex hull of the cell's extracted control net (the net is subdivided with the cell,
//! so the bound tightens as the tree descends), cells whose bounds exclude zero are dropped,
//! and survivors are split at midpoints until they are leaves. Each leaf seeds a 2×2 Newton
//! iteration on the cross-product system at the sign changes along its edges, at corners
//! where both components vanish, and at its centre (so a tangency, a double root with no
//! sign change, is still reached). The parameter-domain boundary edges and corners are
//! seeded explicitly, so a crossing on the boundary or at a corner is found from either line
//! direction. There is no subdivision budget: every transverse crossing is reported.
//!
//! A converged point is accepted when the line point and the surface point agree within
//! [`INTERSECTION_TOLERANCE`] (plus the rounding floor of a distant line origin); tangencies
//! are reported, once: hits whose connecting stretch of line stays within the tolerance of the
//! surface are merged into one.
//!
//! Where the line lies in the surface over a run, the run gives one point at its low end in
//! line order: the runs are found by sampling the line inside the surface's box, their ends
//! refined by bisection, and the cells and hits that fall inside a run are dropped.

use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Point2, Point3, Vector3};
use cw_nurbs::{Homogeneous, NurbsCurve3, NurbsSurface};

use crate::conventions::INTERSECTION_TOLERANCE;
use crate::intersect::hits::PointHits;
use crate::intersect::line::LineRef;
use crate::intersect::solve::{Cand, Cands, accept, real_roots};
use crate::surface::{Plane, Surface};

const TOL: f64 = INTERSECTION_TOLERANCE;

/// Ulps of the origin-to-point vector that the perpendicular-residual subtraction can leave as
/// rounding noise when the line origin is far from the surface: both `w` and its projection
/// carry `w`-scale components, so the difference keeps a few ulps of `|w|` (an oblique
/// direction at `1e6` away measures ~0.9 ulps of `1e6`, above `TOL`). The
/// acceptance floor of the residual tracks that noise, so an exact hit is never rejected for
/// being indistinguishable from the rounding of its own configuration; a miss only survives
/// when it is larger than the configuration can represent.
const DISTANT_ORIGIN_NOISE_ULPS: f64 = 8.0;

/// A subdivision cell stops refining once it is narrower than this fraction of its direction's
/// parameter range.
const SURFACE_SPLIT_REL: f64 = 1e-12;

/// Samples of the line inside the surface's box when looking for overlap runs.
const OVERLAP_SAMPLES: usize = 64;

/// Samples per parameter-domain boundary edge of the explicit boundary sweep.
const SURFACE_EDGE_SAMPLES: usize = 256;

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

/// Merges parameter intervals that touch or overlap (within `slack`) into runs, in ascending
/// order.
fn merge_runs(mut runs: Vec<(f64, f64)>, slack: f64) -> Vec<(f64, f64)> {
    runs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in runs {
        match out.last_mut() {
            Some(last) if lo <= last.1 + slack => last.1 = last.1.max(hi),
            _ => out.push((lo, hi)),
        }
    }
    out
}

/// Replaces the candidates inside the overlap runs by one candidate at the start of each run.
fn overlap_candidates(cands: &mut Cands, runs: &[(f64, f64)], slack: f64) {
    if runs.is_empty() {
        return;
    }
    let kept: Vec<Cand> = cands
        .iter()
        .copied()
        .filter(|c| {
            !runs
                .iter()
                .any(|&(lo, hi)| c.t >= lo - slack && c.t <= hi + slack)
        })
        .collect();
    *cands = Cands::new();
    for c in kept {
        cands.push(c);
    }
    for &(lo, _) in runs {
        cands.push(Cand {
            t: lo,
            critical: false,
        });
    }
}

/// Candidate line parameters where `line` meets the NURBS curve `c`, in the order they are
/// found. Pieces of the curve lying on the line form overlap runs; each run gives one
/// candidate at its start in line order (clamped to the line's range), and no other.
pub(crate) fn line_nurbs_curve(line: &LineRef, c: &NurbsCurve3, cands: &mut Cands) {
    let (o, d) = (line.origin, line.dir);
    let dd = d.length_squared();
    // The unit direction turns the cross-product residual into the Cartesian distance to the
    // line, which is independent of the segment length and of the weight scale.
    let dhat = d / dd.sqrt();
    let mut runs = Vec::new();
    let mut found = Cands::new();
    for (_, _, poly) in bezier_pieces(c) {
        // Bernstein coefficients of each component of (C − o) × d, weights included: a linear
        // functional of the homogeneous polygon, so the coefficients are the functional
        // applied to the control points. These drive the root isolation below.
        let mut comps: Vec<Vec<f64>> = Vec::with_capacity(3);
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
            comps.push(v);
        }
        // Overlap is classified in Cartesian distance: the weights are positive, so the piece
        // lies in the convex hull of its dehomogenised control points, and the distance to the
        // line is a convex combination of the control-point distances. A weight that is not
        // positive and finite gives no such hull, so the piece is not an overlap.
        let mut on_line = true;
        for h in poly.iter() {
            let w = h[3];
            if w <= 0.0 || !w.is_finite() {
                on_line = false;
                break;
            }
            let p = Point3::new(h[0] / w, h[1] / w, h[2] / w);
            if (p - o).cross(dhat).length() > TOL {
                on_line = false;
                break;
            }
        }
        // A piece on the line is an overlap: its line-parameter extent joins the runs (its
        // roots would be degenerate anyway).
        if on_line {
            let (a, b) = (
                (eval_poly(&poly, 0.0) - o).dot(d) / dd,
                (eval_poly(&poly, 1.0) - o).dot(d) / dd,
            );
            let (a, b) = (a.min(b).max(line.lo), a.max(b).min(line.hi));
            if a <= b {
                runs.push((a, b));
            }
            continue;
        }
        for v in comps.iter() {
            // The roots of the piece and its derivative roots (tangencies), mapped from the
            // local Bézier parameter to a line parameter through the curve point.
            let power = bernstein_to_power(v);
            let dpower = bernstein_to_power(&bernstein_derivative(v));
            for s in &real_roots(&power, 0.0, 1.0) {
                let q = eval_poly(&poly, *s);
                found.push(Cand {
                    t: (q - o).dot(d) / dd,
                    critical: false,
                });
            }
            for s in &real_roots(&dpower, 0.0, 1.0) {
                let q = eval_poly(&poly, *s);
                found.push(Cand {
                    t: (q - o).dot(d) / dd,
                    critical: true,
                });
            }
        }
    }
    let slack = TOL / dd.sqrt();
    overlap_candidates(&mut found, &merge_runs(runs, slack), slack);
    for c in found.iter() {
        cands.push(*c);
    }
}

/// Points where the plane meets the NURBS curve `c`, in ascending curve parameter. Pieces of
/// the curve lying in the plane form overlap runs; each run gives one point at its start.
pub(crate) fn plane_nurbs_curve(plane: &Plane, c: &NurbsCurve3) -> PointHits {
    let (n, o) = (plane.unit_normal(), plane.origin());
    if n.is_zero_length() {
        return PointHits::new();
    }
    let mut cands = Cands::new();
    let mut runs = Vec::new();
    for (lo, hi, poly) in bezier_pieces(c) {
        // The plane residual times the weight: `n·(C − o)·W` is a polynomial of the piece
        // whose Bernstein coefficients are the functional applied to the control points.
        // These drive the root isolation below.
        let v: Vec<f64> = poly
            .iter()
            .map(|h| {
                n.x * (h[0] - o.x * h[3]) + n.y * (h[1] - o.y * h[3]) + n.z * (h[2] - o.z * h[3])
            })
            .collect();
        // Overlap is classified in Cartesian distance: the weights are positive, so the piece
        // lies in the convex hull of its dehomogenised control points, and the plane residual
        // (the unit normal dotted with the offset) is a convex combination of the
        // control-point residuals. A weight that is not positive and finite gives no such
        // hull, so the piece is not an overlap.
        let mut on_plane = true;
        for h in poly.iter() {
            let w = h[3];
            if w <= 0.0 || !w.is_finite() {
                on_plane = false;
                break;
            }
            let p = Point3::new(h[0] / w, h[1] / w, h[2] / w);
            if (n.dot(p - o)).abs() > TOL {
                on_plane = false;
                break;
            }
        }
        if on_plane {
            runs.push((lo, hi));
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
    overlap_candidates(&mut cands, &merge_runs(runs, 0.0), 0.0);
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

/// Newton-polishes the seed `uv` onto the line through the surface and returns the surface
/// point when it lies within [`INTERSECTION_TOLERANCE`] of the line (plus the rounding floor
/// of a distant origin, [`DISTANT_ORIGIN_NOISE_ULPS`]). The loop ends when the step stalls,
/// when the system is singular at the iterate (a tangency or a contained line), or after 40
/// iterations; the acceptance test applies to the final iterate in every case.
///
/// The system is the two cross-product components with the largest minor of `d` (at a root of
/// both the third component vanishes too, the cross product being perpendicular to `d`).
fn newton_on_line(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    mut uv: Point2,
    ur: Interval,
    vr: Interval,
) -> Option<(Point3, Point2)> {
    let (o, d) = (line.origin, line.dir);
    for _ in 0..40 {
        let dd = surface.evaluate(uv, 1).ok()?;
        let f = cross_comps(dd.point - o, d);
        let fu = cross_comps(dd.du, d);
        let fv = cross_comps(dd.dv, d);
        let (fa, fb) = (f[axes.0], f[axes.1]);
        let (j00, j01, j10, j11) = (fu[axes.0], fv[axes.0], fu[axes.1], fv[axes.1]);
        let det = j00 * j11 - j01 * j10;
        if !det.is_finite() || det == 0.0 {
            break;
        }
        let step_u = (fb * j01 - fa * j11) / det;
        let step_v = (fa * j10 - fb * j00) / det;
        // Steps are clamped into the parameter range: a root on the boundary keeps the
        // iteration there instead of losing it to an out-of-range evaluation.
        let next = Point2::new(
            (uv.x + step_u).clamp(ur.start, ur.end),
            (uv.y + step_v).clamp(vr.start, vr.end),
        );
        if !(next.x.is_finite() && next.y.is_finite()) || next.distance_to(uv) < 1e-15 {
            break;
        }
        uv = next;
    }
    let dd = surface.evaluate(uv, 0).ok()?;
    // The perpendicular residual is computed directly with the unit line direction: subtracting
    // the squared projection from the squared length can round a nonzero residual to zero (or a
    // zero residual away) when the line origin is far from the surface. The floor scales with
    // the rounding noise of that configuration.
    let dhat = d / d.length();
    let w = dd.point - o;
    let perp = w - dhat * w.dot(dhat);
    let tol = TOL + DISTANT_ORIGIN_NOISE_ULPS * f64::EPSILON * w.length();
    (perp.length() <= tol).then_some((dd.point, uv))
}

/// Polishes a tangency: where the line touches the surface, the cross-product system is
/// singular and Newton on it converges only slowly, so the touching point is solved instead
/// from the residual component with the larger gradient together with the Jacobian
/// determinant of the system, both of which have a simple root there. Returns the surface
/// point when the polished iterate lies within the tolerance of the line.
fn polish_tangency(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    mut uv: Point2,
    ur: Interval,
    vr: Interval,
) -> Option<Point3> {
    let (o, d) = (line.origin, line.dir);
    for _ in 0..40 {
        let s = surface.evaluate(uv, 2).ok()?;
        let f = cross_comps(s.point - o, d);
        let (fu, fv) = (cross_comps(s.du, d), cross_comps(s.dv, d));
        let (fuu, fuv, fvv) = (
            cross_comps(s.duu, d),
            cross_comps(s.duv, d),
            cross_comps(s.dvv, d),
        );
        let (a, b) = axes;
        let det = fu[a] * fv[b] - fv[a] * fu[b];
        let det_u = fuu[a] * fv[b] + fu[a] * fuv[b] - fuv[a] * fu[b] - fv[a] * fuu[b];
        let det_v = fuv[a] * fv[b] + fu[a] * fvv[b] - fvv[a] * fu[b] - fv[a] * fuv[b];
        let k = if fu[a].hypot(fv[a]) >= fu[b].hypot(fv[b]) {
            a
        } else {
            b
        };
        let (g, gu, gv) = (f[k], fu[k], fv[k]);
        let jd = gu * det_v - gv * det_u;
        if !jd.is_finite() || jd == 0.0 {
            break;
        }
        let step_u = (gv * det - g * det_v) / jd;
        let step_v = (g * det_u - gu * det) / jd;
        let next = Point2::new(
            (uv.x + step_u).clamp(ur.start, ur.end),
            (uv.y + step_v).clamp(vr.start, vr.end),
        );
        if !(next.x.is_finite() && next.y.is_finite()) || next.distance_to(uv) < 1e-16 {
            uv = next;
            break;
        }
        uv = next;
    }
    let p = surface.evaluate(uv, 0).ok()?.point;
    let dhat = d / d.length();
    let w = p - o;
    let perp = w - dhat * w.dot(dhat);
    let tol = TOL + DISTANT_ORIGIN_NOISE_ULPS * f64::EPSILON * w.length();
    (perp.length() <= tol).then_some(p)
}

/// The conservative bound of both residual components over the parameter cell
/// `[u0, u1] × [v0, v1]`, and of the line parameter of the cell's points: the cell is
/// extracted as its own clamped patch and each quantity is bounded by the convex hull of the
/// extracted control net (a B-spline basis is non-negative and sums to one, so each quantity
/// is a convex combination of the net's values; with positive weights the line parameter of
/// a point is bounded by those of the dehomogenised control points). The extracted net is
/// local to the cell, so the bound tightens as the split tree descends. `None` when the cell
/// cannot be extracted; the caller then treats the cell as unbounded and keeps splitting it.
#[allow(clippy::too_many_arguments)] // The bound needs the surface, the ray and the cell.
fn cell_bounds(
    s: &NurbsSurface,
    o: Point3,
    d: Vector3,
    axes: (usize, usize),
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
) -> Option<CellBounds> {
    let patch = s.extract(u0, u1, v0, v1).ok()?;
    let dd = d.length_squared();
    let mut b = CellBounds {
        a: (f64::INFINITY, f64::NEG_INFINITY),
        b: (f64::INFINITY, f64::NEG_INFINITY),
        t: (f64::INFINITY, f64::NEG_INFINITY),
    };
    for h in patch.homogeneous_points() {
        let v = Vector3::new(h[0] - o.x * h[3], h[1] - o.y * h[3], h[2] - o.z * h[3]);
        let c = cross_comps(v, d);
        b.a = (b.a.0.min(c[axes.0]), b.a.1.max(c[axes.0]));
        b.b = (b.b.0.min(c[axes.1]), b.b.1.max(c[axes.1]));
        let t = if h[3] > 0.0 {
            v.dot(d) / (h[3] * dd)
        } else {
            f64::NAN
        };
        b.t = if t.is_finite() {
            (b.t.0.min(t), b.t.1.max(t))
        } else {
            (f64::NEG_INFINITY, f64::INFINITY)
        };
    }
    Some(b)
}

/// The bounds [`cell_bounds`] returns: both residual components and the line parameter.
struct CellBounds {
    a: (f64, f64),
    b: (f64, f64),
    t: (f64, f64),
}

/// The two selected residual components at `uv`, or `None` when the evaluation fails.
fn residual_at(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    uv: Point2,
) -> Option<[f64; 2]> {
    let dd = surface.evaluate(uv, 0).ok()?;
    let c = cross_comps(dd.point - line.origin, line.dir);
    Some([c[axes.0], c[axes.1]])
}

/// True when both residual components are within the intersection tolerance (the residual is
/// the distance to the line scaled by the direction's length).
#[inline]
fn touches(c: [f64; 2], line: &LineRef) -> bool {
    let eps = TOL * line.dir.length();
    c[0].abs() <= eps && c[1].abs() <= eps
}

/// Seeds Newton in the leaf cell `cell = [u0, u1, v0, v1]`: at the sign changes of both
/// components along its four edges (by linear interpolation of the corner residuals), at
/// corners where both components vanish, and at the cell centre.
fn contour_leaf(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    cell: [f64; 4],
    seeds: &mut Vec<Point2>,
) {
    let [u0, u1, v0, v1] = cell;
    seeds.push(Point2::new(u0 + 0.5 * (u1 - u0), v0 + 0.5 * (v1 - v0)));
    let uvs = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
    let mut corner = [[0.0; 2]; 4];
    for (k, &(u, v)) in uvs.iter().enumerate() {
        match residual_at(surface, line, axes, Point2::new(u, v)) {
            Some(c) => corner[k] = c,
            None => return,
        }
        if touches(corner[k], line) {
            seeds.push(Point2::new(u, v));
        }
    }
    // Edges in order: bottom, right, top, left.
    for (i, j) in [(0, 1), (1, 2), (2, 3), (3, 0)] {
        for comp in 0..2 {
            let (fa, fb) = (corner[i][comp], corner[j][comp]);
            if sign_of(fa) != sign_of(fb) {
                let t = fa / (fa - fb);
                let (ua, va) = uvs[i];
                let (ub, vb) = uvs[j];
                seeds.push(Point2::new(ua + (ub - ua) * t, va + (vb - va) * t));
            }
        }
    }
}

/// The explicit boundary sweep of one parameter-domain edge: the residual along the edge is
/// scanned on a fine grid; every sign change seeds Newton at its interpolated crossing and
/// every sample where both components vanish seeds Newton there.
fn sweep_edge(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    fix_u: Option<f64>,
    fix_v: Option<f64>,
    span: Interval,
    seeds: &mut Vec<Point2>,
) {
    let mut prev: Option<(f64, [f64; 2])> = None;
    for k in 0..=SURFACE_EDGE_SAMPLES {
        let t = span.start + (span.end - span.start) * (k as f64) / SURFACE_EDGE_SAMPLES as f64;
        let uv = match (fix_u, fix_v) {
            (Some(u), None) => Point2::new(u, t),
            (None, Some(v)) => Point2::new(t, v),
            _ => return,
        };
        let Some(cur) = residual_at(surface, line, axes, uv) else {
            prev = None;
            continue;
        };
        if touches(cur, line) {
            seeds.push(uv);
        }
        if let Some((pt, p)) = prev {
            for comp in 0..2 {
                if sign_of(p[comp]) != sign_of(cur[comp]) {
                    let f = p[comp] / (p[comp] - cur[comp]);
                    let tp = pt + (t - pt) * f;
                    seeds.push(match fix_u {
                        Some(u) => Point2::new(u, tp),
                        None => Point2::new(tp, fix_v.unwrap_or(t)),
                    });
                }
            }
        }
        prev = Some((t, cur));
    }
}

/// The line-parameter range of `line` inside the box of the surface's control points
/// (widened by the tolerance), or `None` when the line misses it.
fn clip_to_box(line: &LineRef, s: &NurbsSurface) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (line.lo, line.hi);
    let pts = s.control_points();
    for axis in 0..3 {
        let get = |p: &Point3| match axis {
            0 => p.x,
            1 => p.y,
            _ => p.z,
        };
        let bmin = pts.iter().map(get).fold(f64::INFINITY, f64::min) - TOL;
        let bmax = pts.iter().map(get).fold(f64::NEG_INFINITY, f64::max) + TOL;
        let (o, d) = (get(&line.origin), get(&(Point3::ORIGIN + line.dir)));
        if d == 0.0 {
            if o < bmin || o > bmax {
                return None;
            }
            continue;
        }
        let (a, b) = ((bmin - o) / d, (bmax - o) / d);
        lo = lo.max(a.min(b));
        hi = hi.min(a.max(b));
    }
    (lo.is_finite() && hi.is_finite() && lo <= hi).then_some((lo, hi))
}

/// The runs of line parameters where the line lies in the surface (within the tolerance),
/// found by sampling the line inside the surface's box; each run's ends are refined by
/// bisection between the last sample off the surface and the first on it.
fn overlap_runs(line: &LineRef, s: &NurbsSurface) -> Vec<(f64, f64)> {
    let Some((a, b)) = clip_to_box(line, s) else {
        return Vec::new();
    };
    let at = |t: f64| line.origin + line.dir * t;
    let on = |t: f64| crate::surface::nurbs_distance(s, at(t)) <= TOL;
    let n = OVERLAP_SAMPLES;
    let ts: Vec<f64> = (0..=n)
        .map(|k| a + (b - a) * (k as f64) / n as f64)
        .collect();
    let flags: Vec<bool> = ts.iter().map(|&t| on(t)).collect();
    let refine = |mut off: f64, mut inside: f64| {
        for _ in 0..80 {
            let m = 0.5 * (off + inside);
            if m == off || m == inside {
                break;
            }
            if on(m) {
                inside = m;
            } else {
                off = m;
            }
        }
        inside
    };
    let mut runs = Vec::new();
    let mut k = 0;
    while k <= n {
        if !flags[k] {
            k += 1;
            continue;
        }
        let first = k;
        while k < n && flags[k + 1] {
            k += 1;
        }
        let last = k;
        k += 1;
        if last < first + 2 {
            // One or two samples on the surface are a crossing or a contact, not a run.
            continue;
        }
        let start = if first == 0 {
            ts[0]
        } else {
            refine(ts[first - 1], ts[first])
        };
        let end = if last == n {
            ts[n]
        } else {
            refine(ts[last + 1], ts[last])
        };
        // A run lies along the surface: long against the tolerance, with the line
        // perpendicular to the surface normal at its middle (a steep crossing of a thin box
        // puts every sample within the tolerance without being an overlap).
        let len = (end - start) * line.dir.length();
        let mid = at(0.5 * (start + end));
        let along = s
            .parameter_at_point(mid)
            .and_then(|uv| s.normal_at_parameter(uv))
            .map(|n| n.dot(line.dir / line.dir.length()).abs() <= 1e-6)
            .unwrap_or(false);
        if len > 1e3 * TOL && along {
            runs.push((start, end));
        }
    }
    runs
}

/// Points where `line` meets the NURBS surface, in ascending line parameter.
pub(crate) fn line_nurbs_surface(line: &LineRef, surface: &Surface) -> PointHits {
    let Surface::Nurbs(s) = surface else {
        return PointHits::new();
    };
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
    let du = s.degree_u();
    let dv = s.degree_v();
    let ku = s.knots_u();
    let kv = s.knots_v();
    let ur = s.u_range();
    let vr = s.v_range();
    let eps_u = (ur.end - ur.start) * SURFACE_SPLIT_REL;
    let eps_v = (vr.end - vr.start) * SURFACE_SPLIT_REL;
    let slack = TOL / d.length();
    let runs = overlap_runs(line, s);
    let in_run = |t0: f64, t1: f64| {
        runs.iter()
            .any(|&(a, b)| t0 >= a - slack && t1 <= b + slack)
    };

    // The domain corners and the boundary edges (where that parameter is not periodic) are
    // seeded explicitly.
    let mut seeds: Vec<Point2> = vec![
        Point2::new(ur.start, vr.start),
        Point2::new(ur.end, vr.start),
        Point2::new(ur.start, vr.end),
        Point2::new(ur.end, vr.end),
    ];
    if s.period_u().is_none() {
        sweep_edge(surface, line, axes, Some(ur.start), None, vr, &mut seeds);
        sweep_edge(surface, line, axes, Some(ur.end), None, vr, &mut seeds);
    }
    if s.period_v().is_none() {
        sweep_edge(surface, line, axes, None, Some(vr.start), ur, &mut seeds);
        sweep_edge(surface, line, axes, None, Some(vr.end), ur, &mut seeds);
    }

    // Knot-span cells, refined by midpoint bisection while both component bounds keep zero;
    // a cell whose bounds exclude zero for either component has no root and is dropped, as
    // is a cell whose points all project into an overlap run (its roots are the run's).
    let mut stack: Vec<[f64; 4]> = Vec::new();
    for i in du..ku.len() - 1 - du {
        if ku[i] >= ku[i + 1] {
            continue;
        }
        for j in dv..kv.len() - 1 - dv {
            if kv[j] >= kv[j + 1] {
                continue;
            }
            stack.push([ku[i], ku[i + 1], kv[j], kv[j + 1]]);
        }
    }
    // A cell whose whole residual range is within the tolerance (plus the rounding floor of
    // a distant origin) needs no further splitting: every point of it is on the line.
    let far = s
        .control_points()
        .iter()
        .map(|p| p.distance_to(o))
        .fold(0.0, f64::max);
    let flat = (TOL + DISTANT_ORIGIN_NOISE_ULPS * f64::EPSILON * far) * d.length();
    while let Some([u0, u1, v0, v1]) = stack.pop() {
        let mut settled = false;
        if let Some(b) = cell_bounds(s, o, d, axes, u0, u1, v0, v1) {
            let excludes = b.a.0 > 0.0 || b.a.1 < 0.0 || b.b.0 > 0.0 || b.b.1 < 0.0;
            if excludes || b.t.1 < line.lo - slack || b.t.0 > line.hi + slack {
                continue;
            }
            if in_run(b.t.0, b.t.1) {
                continue;
            }
            settled =
                b.a.0
                    .abs()
                    .max(b.a.1.abs())
                    .max(b.b.0.abs())
                    .max(b.b.1.abs())
                    <= flat;
        }
        let tiny = settled || u1 - u0 <= eps_u && v1 - v0 <= eps_v;
        // Overflow-safe midpoints; a midpoint that rounds onto an endpoint cannot split.
        let um = u0 + 0.5 * (u1 - u0);
        let vm = v0 + 0.5 * (v1 - v0);
        let (su, sv) = (u0 < um && um < u1, v0 < vm && vm < v1);
        if tiny || !(su || sv) {
            contour_leaf(surface, line, axes, [u0, u1, v0, v1], &mut seeds);
            continue;
        }
        match (su, sv) {
            (true, true) => {
                stack.push([u0, um, v0, vm]);
                stack.push([um, u1, v0, vm]);
                stack.push([u0, um, vm, v1]);
                stack.push([um, u1, vm, v1]);
            }
            (true, false) => {
                stack.push([u0, um, v0, v1]);
                stack.push([um, u1, v0, v1]);
            }
            _ => {
                stack.push([u0, u1, v0, vm]);
                stack.push([u0, u1, vm, v1]);
            }
        }
    }

    let mut hits: Vec<(f64, Point3)> = Vec::new();
    for uv in seeds.iter() {
        if let Some((p, uv)) = newton_on_line(surface, line, axes, *uv, ur, vr) {
            // A root where the line runs along the surface is a tangency: polish it.
            let p = match surface.normal_at_parameter(uv) {
                Ok(n) if n.dot(d / d.length()).abs() <= 1e-4 => {
                    polish_tangency(surface, line, axes, uv, ur, vr).unwrap_or(p)
                }
                _ => p,
            };
            let t = (p - o).dot(d) / d.length_squared();
            if line.point_in_range(t).is_some() && !in_run(t, t) {
                hits.push((t, p));
            }
        }
    }
    for &(a, _) in runs.iter() {
        hits.push((a, o + d * a));
    }
    hits.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Merge hits whose connecting stretch of line stays within the tolerance of the surface
    // (the points a tangency's double root scatters along the line), keeping their mean.
    // A run start stands alone: the stretch after it lies on the surface by definition.
    let mut groups: Vec<(f64, usize, bool)> = Vec::new();
    for &(t, _) in hits.iter() {
        let is_run = runs.iter().any(|&(a, _)| a == t);
        if let Some(last) = groups.last_mut()
            && !last.2
            && !is_run
        {
            let prev = last.0 / last.1 as f64;
            let mid = o + d * (0.5 * (prev + t));
            if (t - prev).abs() <= slack || crate::surface::nurbs_distance(s, mid) <= TOL {
                last.0 += t;
                last.1 += 1;
                continue;
            }
        }
        groups.push((t, 1, is_run));
    }
    let mut out = PointHits::new();
    for &(sum, count, _) in groups.iter() {
        let t = sum / count as f64;
        if let Some(q) = line.point_in_range(t)
            && !out.as_slice().iter().any(|r| r.distance_to(q) <= TOL)
        {
            out.push(q);
        }
    }
    out
}
