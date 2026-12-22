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
//! the convex hull of the cell's extracted control net (the cell is extracted as its own
//! clamped patch, so the net is subdivided with the cell and the bound tightens as the tree
//! descends), cells whose bounds exclude zero are dropped, and survivors are split at
//! midpoints until they are leaves, whose corners are contoured to seed a 2×2 Newton
//! iteration on the cross-product system. The parameter-domain boundary edges are
//! swept explicitly: a seeding pass that samples sign changes of the residual components on
//! the nonperiodic edges and seeds Newton at their interpolated crossings. Seeding is not a
//! guarantee of a reportable root — a transverse corner contact is reported in one line
//! direction only (UNCERTAIN item 45), and a crossing on an edge can still go unreported
//! when its parameter preimage is unrepresentable (item 43).
//! Acceptance is the final checks on the final iterate — on the step-size break or on budget
//! exhaustion alike: the perpendicular residual with the unit direction is within
//! [`INTERSECTION_TOLERANCE`] (plus the distant-origin noise floor of
//! [`DISTANT_ORIGIN_NOISE_ULPS`]), and the direction is not classified as a tangency — its
//! absolute cosine with the surface normal is above [`TANGENCY_COS_REL`], the check
//! inclusive — a final-iterate classification distinct from the in-loop scale-free Jacobian
//! guard ([`SINGULAR_JACOBIAN_REL`]). A contained line makes the Jacobian singular everywhere along
//! it, so every seed on the overlapping portion is rejected and nothing is reported there,
//! matching [`OVERLAP_REPORTS_NOTHING`](crate::conventions::OVERLAP_REPORTS_NOTHING): the
//! rejection scopes to the overlapping seeds, and a query whose seeds also reach a transverse
//! crossing elsewhere can pass both guards (UNCERTAIN items 23 and 24). A tangency is
//! singular at its contact point and is not reported (UNCERTAIN items 23 and 24).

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
/// carry `w`-scale components, so the difference keeps a few ulps of `|w|` (fix-cycle round 2,
/// P3: an oblique direction at `1e6` away measures ~0.9 ulps of `1e6`, above `TOL`). The
/// acceptance floor of the residual tracks that noise, so an exact hit is never rejected for
/// being indistinguishable from the rounding of its own configuration; a miss only survives
/// when it is larger than the configuration can represent.
const DISTANT_ORIGIN_NOISE_ULPS: f64 = 8.0;

/// A subdivision cell stops refining once it is narrower than this fraction of its direction's
/// parameter range, or once the leaf cap stops subdivision when the bounds stay
/// conservative over a whole region. The cap bounds subdivision only: the cells it leaves
/// unrefined are still queued; each still faces bounds pruning when popped, and a cell
/// that pruning has not dropped is contoured at its current size. The contouring can
/// produce zero seeds; any seeds it does produce run through Newton.
const SURFACE_SPLIT_REL: f64 = 1e-12;
const SURFACE_MAX_LEAVES: usize = 100_000;

/// Samples per parameter-domain boundary edge of the explicit boundary sweep.
const SURFACE_EDGE_SAMPLES: usize = 256;

/// A Newton root is rejected while the cross-product system is singular relative to the angles
/// of its two component-gradient columns: the determinant is the product of the column norms
/// times the sine of the angle between them, so dividing by both column norms leaves a
/// scale-free sine. A raw determinant compared against the squared entries misjudges columns
/// whose norm is set by a tight parameter knot (a derivative of 1e8 against an entry of 1) and
/// rejects a transversal crossing; the sine is invariant to that scaling. A contained line
/// keeps both columns parallel to the surface normal and is rejected here as before. An
/// absolute floor alone lets the iteration stop at a double root a distance short of the
/// tangency, whose perpendicular residual is already within tolerance, and report the contact.
const SINGULAR_JACOBIAN_REL: f64 = 1e-6;

/// Absolute cosine of the angle between the line direction and the surface normal at the
/// returned root, at or below which the root is classified as a tangency and not reported
/// (the check is inclusive; UNCERTAIN item 24): the iteration can stall at a double root a
/// distance short of a tangency, the perpendicular residual already within tolerance (the
/// measured stall cosine is ~1e-8), while a transversal crossing whose direction is well
/// away from the surface keeps a cosine of order one even when the parameter columns are
/// badly scaled. A transversal crossing at a shallow angle — a direction nearly parallel to
/// the surface, e.g. `(1, 0, 5e-7)` against an XY patch — also falls at or below the
/// threshold and is not reported, even though the selected residual coordinates have
/// orthogonal Jacobian columns; that classification is distinct from the in-loop scale-free
/// Jacobian guard ([`SINGULAR_JACOBIAN_REL`]).
const TANGENCY_COS_REL: f64 = 1e-6;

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
    // The unit direction turns the cross-product residual into the Cartesian distance to the
    // line, which is independent of the segment length and of the weight scale.
    let dhat = d / dd.sqrt();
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

/// Newton-polishes the seed `uv` onto the line through the surface. The loop ends on the
/// step-size break or on its 40-iteration budget, and the final iterate — on either ending —
/// is returned when it passes the post-loop checks: the perpendicular residual with the
/// unit direction within [`INTERSECTION_TOLERANCE`] (plus the distant-origin noise floor of
/// [`DISTANT_ORIGIN_NOISE_ULPS`]), and the direction not classified as a tangency
/// ([`TANGENCY_COS_REL`]). Acceptance is the final checks, not the iteration's convergence.
///
/// The system is the two cross-product components with the largest minor of `d` (at a root of
/// both the third component vanishes too, the cross product being perpendicular to `d`). A
/// singular Jacobian — a tangency, or a contained line — rejects the seed, judged by the sine
/// of the angle between the component-gradient columns ([`SINGULAR_JACOBIAN_REL`]), which is
/// invariant to parameter-column scaling; a double root the iteration stops short of is
/// rejected by the tangency classification of the returned root ([`TANGENCY_COS_REL`]).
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
        // Scale-invariant singularity measure: the sine of the angle between the two
        // component-gradient columns. The two unit columns' squared entries sum to exactly 2,
        // so the relative floor is twice SINGULAR_JACOBIAN_REL. Scaling the columns by the
        // knot density leaves the 2x2 Newton step unchanged (J D^-1 solves the same system),
        // so only the rejection changes.
        let cu = (j00 * j00 + j10 * j10).sqrt();
        let cv = (j01 * j01 + j11 * j11).sqrt();
        let det_s = if cu > 0.0 && cv > 0.0 {
            det / (cu * cv)
        } else {
            0.0
        };
        // The in-loop rejection scopes to this candidate iterate: a non-finite `det_s` or
        // `|det_s| <= 2 * SINGULAR_JACOBIAN_REL` rejects it, while a seed whose query also
        // reaches a transverse crossing can pass this test and the final-iterate tangency
        // classification alike (UNCERTAIN item 24).
        if !det_s.is_finite() || det_s.abs() <= 2.0 * SINGULAR_JACOBIAN_REL {
            if std::env::var_os("NURBS_DEBUG").is_some() {
                eprintln!("DBG newton reject singular det_s={det_s:?}");
            }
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
    // The perpendicular residual is computed directly with the unit line direction: subtracting
    // the squared projection from the squared length can round a nonzero residual to zero (or a
    // zero residual away) when the line origin is far from the surface. The floor then scales
    // with the rounding noise of the far configuration ([`DISTANT_ORIGIN_NOISE_ULPS`]): an
    // oblique direction leaves ~2 ulps of |w| of noise even at an exact hit, which the fixed
    // tolerance alone would reject (fix-cycle round 2, P3).
    let dhat = d / d.length();
    let w = dd.point - o;
    let perp = w - dhat * w.dot(dhat);
    let tol = TOL + DISTANT_ORIGIN_NOISE_ULPS * f64::EPSILON * w.length();
    if perp.length() > tol {
        if std::env::var_os("NURBS_DEBUG").is_some() {
            eprintln!(
                "DBG newton reject perp={:?} at ({:.17}, {:.17})",
                perp.length(),
                uv.x,
                uv.y
            );
        }
        return None;
    }
    // Tangency classification at the returned root: a double root the iteration stalls at
    // keeps a perpendicular residual within tolerance, but there the direction lies in the
    // tangent plane, so the absolute cosine between the direction and the surface normal
    // collapses. The check is inclusive: a transversal crossing at a shallow angle — a
    // direction nearly parallel to the surface — is rejected here too, even when the
    // selected residual coordinates have orthogonal Jacobian columns; a final-iterate
    // classification, distinct from the in-loop scale-free Jacobian guard
    // ([`SINGULAR_JACOBIAN_REL`], UNCERTAIN item 24).
    let n = cross_comps(dd.du, dd.dv);
    let nn2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
    let cos = if nn2 > 0.0 {
        (dhat.x * n[0] + dhat.y * n[1] + dhat.z * n[2]).abs() / nn2.sqrt()
    } else {
        0.0
    };
    if cos <= TANGENCY_COS_REL {
        if std::env::var_os("NURBS_DEBUG").is_some() {
            eprintln!("DBG newton reject tangency cos={cos:?}");
        }
        None
    } else {
        if std::env::var_os("NURBS_DEBUG").is_some() {
            eprintln!("DBG newton ACCEPT at ({:.17}, {:.17})", uv.x, uv.y);
        }
        Some(dd.point)
    }
}

/// The index of the knot span containing `x` in a direction of degree `p`: the largest `i` in
/// `[p, knots.len() − 1 − p]` with `knots[i] <= x`, so `[knots[i], knots[i + 1]]` is the span
/// interval and the basis is nonzero over the control block around `i`.
/// The conservative bound of both residual components over the parameter cell
/// `[u0, u1] × [v0, v1]`: the cell is extracted as its own clamped patch, and each component
/// is bounded by the convex hull of the extracted control net. The convex hull property makes
/// the bound valid (a B-spline basis is non-negative and the products sum to one, so the
/// component is a convex combination of the net's values), and the extracted net is local to
/// the cell: as the split tree descends the control net is subdivided with the cell, so the
/// bound tightens toward the component's true range on the cell. Bounding a block of the
/// parent surface's net instead would not tighten — the clamped endpoint knots give some
/// bases a full-domain support, keeping the whole net's extremes (e.g. a far-off control
/// point) in every descendant's hull, so regions the section never enters keep splitting
/// and consume the leaf cap before transverse hits are reached
/// (fix-cycle round 2, N3). `None` when the cell cannot be extracted; the caller then treats
/// the cell as unbounded and keeps splitting it, which stays correct.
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
) -> Option<((f64, f64), (f64, f64))> {
    let patch = s.extract(u0, u1, v0, v1).ok()?;
    let hw = patch.homogeneous_points();
    let mut a = (f64::INFINITY, f64::NEG_INFINITY);
    let mut b = (f64::INFINITY, f64::NEG_INFINITY);
    for h in hw {
        let v = Vector3::new(h[0] - o.x * h[3], h[1] - o.y * h[3], h[2] - o.z * h[3]);
        let c = cross_comps(v, d);
        a.0 = a.0.min(c[axes.0]);
        a.1 = a.1.max(c[axes.0]);
        b.0 = b.0.min(c[axes.1]);
        b.1 = b.1.max(c[axes.1]);
    }
    Some((a, b))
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

/// Seeds Newton from the sign changes of both components along the four edges of the leaf
/// cell `cell = [u0, u1, v0, v1]`, by linear interpolation of the corner residuals (the
/// marching-squares rule of the removed contour grid, per leaf).
fn contour_leaf(
    surface: &Surface,
    line: &LineRef,
    axes: (usize, usize),
    cell: [f64; 4],
    seeds: &mut Vec<Point2>,
) {
    let [u0, u1, v0, v1] = cell;
    let uvs = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
    let mut corner = [[0.0; 2]; 4];
    for (k, &(u, v)) in uvs.iter().enumerate() {
        match residual_at(surface, line, axes, Point2::new(u, v)) {
            Some(c) => corner[k] = c,
            None => return,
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
/// scanned on a fine grid and every sign change seeds Newton at its interpolated crossing.
/// The contour's zero-positive sign convention hides a root that lies on an edge of the
/// parameter domain, so the edges are processed on their own; a component that vanishes along
/// the whole edge produces no sign change and gives no localisation, leaving the seeds to the
/// other component (or reporting nothing when both vanish, an overlap).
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

    // The explicit boundary sweep first: a seeding pass over the edges of the parameter
    // domain, swept when that parameter is not periodic — sampled sign changes seed Newton,
    // but a seed need not become a reportable root (UNCERTAIN items 43 and 45).
    let mut seeds: Vec<Point2> = Vec::new();
    if s.period_u().is_none() {
        sweep_edge(surface, line, axes, Some(ur.start), None, vr, &mut seeds);
        sweep_edge(surface, line, axes, Some(ur.end), None, vr, &mut seeds);
    }
    if s.period_v().is_none() {
        sweep_edge(surface, line, axes, None, Some(vr.start), ur, &mut seeds);
        sweep_edge(surface, line, axes, None, Some(vr.end), ur, &mut seeds);
    }

    // Knot-span cells, refined by midpoint bisection while both component bounds keep zero;
    // a cell whose bounds exclude zero for either component has no root and is dropped.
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
    // A cell's bound is the convex hull of its extracted control net (see `cell_bounds`):
    // the net is subdivided with the cell as the tree descends, so the bounds tighten toward
    // each cell's true residual range and regions the section never enters are pruned instead
    // of consuming the leaf cap (fix-cycle round 2, N3). Insertion-preserving geometry: the
    // boundary sweeps, the contouring and the Newton iteration keep evaluating the original
    // surface; a failed extraction leaves the cell unbounded and it is split further, which
    // stays correct.
    let mut leaves = 0usize;
    let mut cap_reported = false;
    while let Some([u0, u1, v0, v1]) = stack.pop() {
        let excludes = match cell_bounds(s, o, d, axes, u0, u1, v0, v1) {
            Some((a, b)) => a.0 > 0.0 || a.1 < 0.0 || b.0 > 0.0 || b.1 < 0.0,
            // Extraction failed: the cell's parameters are outside the surface's range or
            // degenerate, which the split tree never produces; treat the cell as unbounded
            // and keep splitting so no region is silently dropped.
            None => false,
        };
        let tiny = u1 - u0 <= eps_u && v1 - v0 <= eps_v;
        if excludes {
            // The bound contains the component's true range, so neither component vanishes
            // on the cell: no root to find.
            continue;
        }
        if tiny || leaves >= SURFACE_MAX_LEAVES {
            if leaves >= SURFACE_MAX_LEAVES && !cap_reported {
                // Budget exhaustion is observable only through the optional NURBS_DEBUG
                // stderr diagnostic below: the returned PointHits carries no exhaustion
                // status, so with the diagnostic unset a search that exhausts the cap and
                // accepts no hit returns the same empty result as a complete miss. Once the
                // cap is reached every further pop that bounds pruning has not already
                // dropped contours at its current size without splitting, so crossings in
                // cells never reached before the cap can be omitted (fix-cycle round 2, N3;
                // UNCERTAIN item 44).
                cap_reported = true;
                if std::env::var_os("NURBS_DEBUG").is_some() {
                    eprintln!(
                        "leaf cap reached ({SURFACE_MAX_LEAVES} leaves); \
                         remaining cells contour unrefined and may omit crossings"
                    );
                }
            }
            leaves += 1;
            contour_leaf(surface, line, axes, [u0, u1, v0, v1], &mut seeds);
        } else {
            // Overflow-safe midpoints: the average of two finite endpoints cannot overflow.
            // A midpoint that rounds onto an endpoint (two adjacent f64 values whose average
            // is not representable, e.g. knots one ulp apart at 2^33) would otherwise
            // reproduce the parent cell, and the last-pushed copy is popped again forever.
            // Splitting only at strictly interior midpoints makes every split shrink the
            // cell in at least one direction, so the split tree is finite and once the leaf
            // cap is reached every pop that bounds pruning has not already dropped contours
            // without pushing.
            let um = u0 + 0.5 * (u1 - u0);
            let vm = v0 + 0.5 * (v1 - v0);
            match (u0 < um && um < u1, v0 < vm && vm < v1) {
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
                (false, true) => {
                    stack.push([u0, u1, v0, vm]);
                    stack.push([u0, u1, vm, v1]);
                }
                (false, false) => {
                    // Neither midpoint is representable strictly inside the cell: it cannot
                    // be split further at this precision, so treat it as a leaf.
                    leaves += 1;
                    contour_leaf(surface, line, axes, [u0, u1, v0, v1], &mut seeds);
                }
            }
        }
    }

    // Contour crossings seed the Newton iteration; points the iteration returns (past the
    // final checks) are kept.
    let mut hits: Vec<(f64, Point3)> = Vec::new();
    for uv in seeds.iter() {
        if let Some(p) = newton_on_line(surface, line, axes, *uv, ur, vr) {
            let t = (p - o).dot(d) / d.length_squared();
            if line.point_in_range(t).is_some() {
                hits.push((t, p));
            }
        }
    }
    // The returned hits carry no exhaustion status: a search that hit the leaf cap and
    // accepted no hit is indistinguishable from a complete miss in the result, except
    // through the optional NURBS_DEBUG stderr diagnostic (UNCERTAIN item 44).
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
