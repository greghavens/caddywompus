//! Section curves traced numerically over the surface parameter domain.
//!
//! The analytic section paths cover the special planes (perpendicular to the surface axis,
//! containing it, or bitangent Villarceau planes of a torus). Any other plane whose section
//! the analytic geometry cannot represent in closed form is routed here, and the section is
//! traced: the plane-distance function `F(u, v) = n·(S(u, v) − o)` is sampled on a coarse grid
//! over the parameter range, its zero crossings are found by edge bisection, chained into
//! ordered loops or open chains, and fitted with a C1 cubic Hermite NURBS. Spans whose
//! sampled midpoint
//! measures further than the refinement target — a quarter of [`TRACER_FIT_TOLERANCE`] —
//! under the fallback-aware deviation measure (the distance to the returned projection
//! iterate when the projection returns a point, the larger of the plane and surface distances
//! otherwise) are refined by projecting their midpoint onto the section (Newton on the plane
//! constraint and the closest-point condition) and re-fitting; the loop also stops early on
//! stagnating insertions or on the round cap. A separate sampled acceptance check re-measures
//! every span midpoint of the fitted curves — spans whose midpoint already sits in the upper
//! half of the tolerance are re-checked at that span's quarter points — and reports the section
//! as an error rather than a loose fit when the worst deviation is over
//! [`TRACER_FIT_TOLERANCE`]; a bulge between the sampled points can still escape it.

use std::collections::{HashMap, HashSet};

use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::conventions::{TRACER_FIT_TOLERANCE, TRACER_SECTION_KNOT_RANGE};
use crate::error::GeomError;

/// Grid points per direction of the marching-squares seed stage.
const GRID_POINTS: usize = 65;

/// Bisection iterations per edge crossing, or until the bracket is below this width.
const BISECT_ITERS: usize = 60;
const BISECT_BRACKET: f64 = 1e-14;

/// Refinement rounds and seed cap per traced loop, so a stubborn fit terminates. The cap is
/// generous: a tight refinement target can need a few thousand seeds on an oblique section.
const MAX_REFINE_ROUNDS: usize = 32;
const MAX_LOOP_POINTS: usize = 8192;

/// Refinement target: the loop compares each span's sampled midpoint error directly against
/// this distance — one quarter of [`TRACER_FIT_TOLERANCE`] — and refines every span that
/// exceeds it; it can also stop on stagnating insertions or on the round cap. The Hermite
/// fit's largest measured deviation — under the fallback-aware measure of [`trace_section`] —
/// can sit between two seed midpoints, so the midpoint sample underestimates the worst
/// measured deviation; the margin buffers the underestimation rather than bounding it.
/// Current choice: a factor of four.
const REFINE_TARGET: f64 = TRACER_FIT_TOLERANCE / 4.0;

/// Enclosed-component search: a section component can lie entirely inside one grid cell
/// (every corner sample shares one sign, so marching squares sees no crossing). Probe the
/// centre and the four quarter centres of every monosign cell — a component containing
/// none of the five probes cannot itself flag its cell (UNCERTAIN item 42), but the cell
/// can still be refined and the component detected when another component sharing it
/// flips a probe or refinement propagates in from a flagged neighbour (the clause below).
/// A cell whose probe flips sign is refined on a `SUBDIV × SUBDIV` sub-lattice and
/// re-crossed there. Refinement propagates
/// across every coarse edge that carries a fine crossing, so an arc continues into a
/// neighbouring cell rather than ending on an interior grid edge — until the cap stops the
/// propagation, and a seam-crossing arc can still end at a periodic seam, the fine pass
/// keying nodes by exact parameter bits (UNCERTAIN item 46). The cap bounds the extra work
/// on pathological surfaces: at most this many cells are refined per trace.
const SUBDIV: usize = 8;
const MAX_REFINED_CELLS: usize = 512;

/// Offset applied to the sample grid in every periodic direction. A section that passes
/// exactly through a grid point makes the cell topology depend on rounding noise (the same
/// surface point can carry different signs at seam-equivalent parameters), so the grid is
/// shifted generically. The shift keeps the seam aligned because the offset grid still spans
/// exactly one period.
const GRID_OFFSET: f64 = 0.3;

/// Sign of a sampled value with zeros counted as positive, so a grid point exactly on the
/// section does not flip the parity of its cell's edge crossings.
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

/// The zero crossing of `F` on a grid edge running from `a` to `b` at the fixed parameter
/// `fixed` (`v` for horizontal edges, `u` for vertical ones), bisected to [`BISECT_BRACKET`].
fn bisect_edge(
    f_at: &dyn Fn(Point2) -> Option<f64>,
    fa: f64,
    fb: f64,
    fixed: f64,
    horizontal: bool,
    a: f64,
    b: f64,
) -> Option<Point2> {
    let at = |t: f64| {
        if horizontal {
            Point2::new(t, fixed)
        } else {
            Point2::new(fixed, t)
        }
    };
    if fa == 0.0 {
        return Some(at(a));
    }
    if fb == 0.0 {
        return Some(at(b));
    }
    let mut a = a;
    let mut b = b;
    let mut fa = fa;
    for _ in 0..BISECT_ITERS {
        if b - a <= BISECT_BRACKET {
            break;
        }
        let m = 0.5 * (a + b);
        let fm = f_at(at(m))?;
        if fm == 0.0 {
            return Some(at(m));
        }
        if sign_of(fa) == sign_of(fm) {
            a = m;
            fa = fm;
        } else {
            b = m;
        }
    }
    Some(at(0.5 * (a + b)))
}

/// Newton-project `target` onto the section curve `{S(u, v) : n·(S − o) = 0}` and return an
/// approximate surface point on the section with its parameters, or `None` when the iteration
/// fails.
///
/// The projection solves the two-equation system: the plane constraint `F = 0`, and the
/// closest-point condition that `S − target` is perpendicular to the section tangent
/// `Fv·du − Fu·dv`. Newton starts at `uv`, the iteration's initial iterate: the result is
/// the approximate surface point the iteration reaches from that start — the iteration can
/// exhaust its budget and return on the plane residual alone, so the point need not satisfy
/// the closest-point condition — callers pass a start inside the parameter region they mean.
fn project_onto_section<E: SurfaceEvaluator>(
    surface: &E,
    origin: Point3,
    normal: Vector3,
    target: Point3,
    mut uv: Point2,
) -> Option<(Point3, Point2)> {
    for _ in 0..40 {
        let d = surface.evaluate(uv, 2).ok()?;
        let diff = d.point - target;
        let fu = normal.dot(d.du);
        let fv = normal.dot(d.dv);
        let f = normal.dot(d.point - origin);
        let tangent = d.du * fv - d.dv * fu;
        let g2 = diff.dot(tangent);
        let duu = normal.dot(d.duu);
        let duv = normal.dot(d.duv);
        let dvv = normal.dot(d.dvv);
        // Derivatives of the tangent (fv, −fu) along u and v.
        let dadu = duv * d.du + fv * d.duu - duu * d.dv - fu * d.duv;
        let dadv = dvv * d.du + fv * d.duv - duv * d.dv - fu * d.dvv;
        let j11 = fu;
        let j12 = fv;
        let j21 = d.du.dot(tangent) + diff.dot(dadu);
        let j22 = d.dv.dot(tangent) + diff.dot(dadv);
        let det = j11 * j22 - j12 * j21;
        if !det.is_finite() || det.abs() < 1e-30 {
            return None;
        }
        let step_u = (-f * j22 + g2 * j12) / det;
        let step_v = (-j11 * g2 + j21 * f) / det;
        if f.abs() <= 1e-10 && step_u.hypot(step_v) <= 1e-12 {
            break;
        }
        // Damped step on the full KKT merit `f² + g2²`: the seed starts with a plane
        // residual near machine epsilon, so damping on the plane residual alone would
        // reject every step, whose quadratic residual is larger.
        let merit = f * f + g2 * g2;
        let mut scale = 1.0;
        let mut moved = false;
        for _ in 0..8 {
            let next = Point2::new(uv.x + scale * step_u, uv.y + scale * step_v);
            if let Ok(nd) = surface.evaluate(next, 2) {
                let nf = normal.dot(nd.point - origin);
                let nfv = normal.dot(nd.dv);
                let nfu = normal.dot(nd.du);
                let ng2 = (nd.point - target).dot(nd.du * nfv - nd.dv * nfu);
                if nf * nf + ng2 * ng2 < merit {
                    uv = next;
                    moved = true;
                    break;
                }
            }
            scale *= 0.5;
        }
        if !moved {
            return None;
        }
    }
    let d = surface.evaluate(uv, 2).ok()?;
    let f = normal.dot(d.point - origin);
    if f.abs() <= 1e-9 {
        Some((d.point, uv))
    } else {
        None
    }
}

/// C1 cubic Hermite fit of an ordered seed loop: chord-length parameters, central-difference
/// tangents, and a triple-knot Bezier chain (the in-handle of a joint uses the incoming
/// chord, which is what makes the joints exactly C1). A closed loop's seeds are the distinct
/// crossings around the loop and its curve closes back onto the first seed.
fn hermite_fit(points: &[Point3], closed: bool) -> Option<NurbsCurve3> {
    let n = points.len();
    let segs = if closed { n } else { n - 1 };
    if segs < 1 {
        return None;
    }
    let mut chords = vec![0.0; segs];
    for i in 0..segs {
        chords[i] = (points[(i + 1) % n] - points[i]).length();
    }
    let total: f64 = chords.iter().sum();
    if total <= 0.0 {
        return None;
    }
    let mut ts = vec![0.0; segs + 1];
    for i in 0..segs {
        ts[i + 1] = ts[i] + chords[i] / total;
    }
    let mut tangents = vec![Vector3::ZERO; n];
    for i in 0..n {
        tangents[i] = if closed {
            let im = (i + n - 1) % n;
            (points[(i + 1) % n] - points[im]) / (chords[im] + chords[i])
        } else if i == 0 {
            (points[1] - points[0]) / chords[0]
        } else if i == n - 1 {
            (points[n - 1] - points[n - 2]) / chords[n - 2]
        } else {
            (points[i + 1] - points[i - 1]) / (chords[i - 1] + chords[i])
        };
    }
    let (k0, k1) = TRACER_SECTION_KNOT_RANGE;
    let mut knots = vec![k0; 4];
    for &ti in &ts[1..segs] {
        let t = k0 + (k1 - k0) * ti;
        knots.push(t);
        knots.push(t);
        knots.push(t);
    }
    knots.extend_from_slice(&[k1; 4]);
    let mut cps = Vec::with_capacity(3 * segs + 1);
    for i in 0..segs {
        let ip = (i + 1) % n;
        cps.push(points[i]);
        cps.push(points[i] + tangents[i] * chords[i] / 3.0);
        cps.push(points[ip] - tangents[ip] * chords[i] / 3.0);
    }
    cps.push(if closed { points[0] } else { points[n - 1] });
    NurbsCurve3::create_non_rational(&cps, 3, &knots, false).ok()
}

/// Trace the section of the plane `n · (p − o) = 0` against `surface`, as one closed or open
/// cubic NURBS curve per surviving chain of crossings, in the order their first crossing is
/// found by the marching-squares scan. The component-to-curve mapping is not one-to-one: a
/// component whose crossings straddle the coarse/fine refinement boundary can survive as
/// more than one chain (the fine crossings are keyed separately from the coarse grid's, so
/// its coarse and fine chains coexist), and a component lying entirely inside one grid cell
/// is searched by the enclosed-component probes only: refinement is triggered when a
/// monosign cell's probes flip sign, so a component containing none of them cannot itself
/// trigger refinement and yields no curve unless its cell is refined — either another
/// component sharing the cell flips one of its probes, or propagation from a refined
/// neighbour enqueues it through a fine crossing on the edge they share (UNCERTAIN
/// item 42). The fit error is the
/// distance from a fitted point to the returned
/// projection iterate when the projection returns a point; when the projection returns no
/// point it falls back to the larger of the point's distance to the plane and its distance
/// to the surface (`distance`), which can understate the distance to their intersection.
///
/// # Errors
/// [`GeomError::InternalValidation`] when the parameter range is unbounded (the tracer
/// needs a finite box), a surface evaluation fails, an open chain ends away from the
/// patch boundary (an incomplete trace), or the maximum sampled deviation of the final fit —
/// measured as the distance to the returned projection iterate when the projection returns
/// a point, falling back to the larger of the plane and surface distances otherwise —
/// exceeds [`TRACER_FIT_TOLERANCE`] (samples: span
/// midpoints plus the conditional quarter-point re-checks); [`GeomError::Nurbs`] when a fit
/// produces an invalid curve.
pub(crate) fn trace_section<E: SurfaceEvaluator>(
    surface: &E,
    origin: Point3,
    normal: Vector3,
    distance: impl Fn(Point3) -> f64,
) -> Result<Vec<NurbsCurve3>, GeomError> {
    let ur = surface.u_range();
    let vr = surface.v_range();
    if !(ur.start.is_finite() && ur.end.is_finite() && vr.start.is_finite() && vr.end.is_finite()) {
        return Err(GeomError::InternalValidation(
            "tracer: unbounded parameter range",
        ));
    }
    let f_at = |uv: Point2| -> Option<f64> {
        surface
            .evaluate(uv, 0)
            .ok()
            .map(|d| normal.dot(d.point - origin))
    };
    let period_u = surface.period_u().is_some();
    let period_v = surface.period_v().is_some();
    let off_u = if period_u { GRID_OFFSET } else { 0.0 };
    let off_v = if period_v { GRID_OFFSET } else { 0.0 };
    let us = linspace(ur.start + off_u, ur.end + off_u, GRID_POINTS);
    let vs = linspace(vr.start + off_v, vr.end + off_v, GRID_POINTS);
    let (nu, nv) = (us.len(), vs.len());
    let mut grid = vec![0.0; nu * nv];
    for i in 0..nu {
        for j in 0..nv {
            grid[i * nv + j] = f_at(Point2::new(us[i], vs[j])).ok_or(
                GeomError::InternalValidation("tracer: surface evaluation failed"),
            )?;
        }
    }
    // Crossings on grid edges. A node is a grid edge: horizontal edges run along u at a
    // fixed v index, vertical edges along v at a fixed u index. On a surface periodic in a
    // direction, the edge at the end of the parameter range is the same surface line as the
    // edge at its start, so the two are merged into one node.
    let mut node_ids: HashMap<(bool, usize, usize), usize> = HashMap::new();
    let mut node_uv: Vec<Point2> = Vec::new();
    let mut adjacency: Vec<Vec<usize>> = Vec::new();
    let mut links: Vec<(usize, usize)> = Vec::new();
    for ci in 0..nu - 1 {
        for cj in 0..nv - 1 {
            let f00 = grid[ci * nv + cj];
            let f10 = grid[(ci + 1) * nv + cj];
            let f11 = grid[(ci + 1) * nv + cj + 1];
            let f01 = grid[ci * nv + cj + 1];
            let mut edges: [Option<usize>; 4] = [None; 4];
            // Bottom, right, top and left edges of the cell, in that order.
            if sign_of(f00) != sign_of(f10) {
                let line = cj;
                if let Some(uv) = bisect_edge(&f_at, f00, f10, vs[cj], true, us[ci], us[ci + 1]) {
                    let id = *node_ids.entry((true, line, ci)).or_insert_with(|| {
                        node_uv.push(uv);
                        adjacency.push(Vec::new());
                        node_uv.len() - 1
                    });
                    node_uv[id] = uv;
                    edges[0] = Some(id);
                }
            }
            if sign_of(f10) != sign_of(f11) {
                let line = if period_u && ci + 1 == nu - 1 {
                    0
                } else {
                    ci + 1
                };
                if let Some(uv) =
                    bisect_edge(&f_at, f10, f11, us[ci + 1], false, vs[cj], vs[cj + 1])
                {
                    let id = *node_ids.entry((false, line, cj)).or_insert_with(|| {
                        node_uv.push(uv);
                        adjacency.push(Vec::new());
                        node_uv.len() - 1
                    });
                    node_uv[id] = uv;
                    edges[1] = Some(id);
                }
            }
            if sign_of(f01) != sign_of(f11) {
                let line = if period_v && cj + 1 == nv - 1 {
                    0
                } else {
                    cj + 1
                };
                if let Some(uv) = bisect_edge(&f_at, f01, f11, vs[cj + 1], true, us[ci], us[ci + 1])
                {
                    let id = *node_ids.entry((true, line, ci)).or_insert_with(|| {
                        node_uv.push(uv);
                        adjacency.push(Vec::new());
                        node_uv.len() - 1
                    });
                    node_uv[id] = uv;
                    edges[2] = Some(id);
                }
            }
            if sign_of(f00) != sign_of(f01) {
                let line = ci;
                if let Some(uv) = bisect_edge(&f_at, f00, f01, us[ci], false, vs[cj], vs[cj + 1]) {
                    let id = *node_ids.entry((false, line, cj)).or_insert_with(|| {
                        node_uv.push(uv);
                        adjacency.push(Vec::new());
                        node_uv.len() - 1
                    });
                    node_uv[id] = uv;
                    edges[3] = Some(id);
                }
            }
            // Pair the crossings of this cell: two crossings always belong to the same arc;
            // four (a saddle) are paired by the sign at the cell centre, which decides which
            // diagonal corners the zero curve separates.
            let present: Vec<usize> = edges.iter().flatten().copied().collect();
            match present.len() {
                2 => links.push((present[0], present[1])),
                4 => {
                    let centre = f_at(Point2::new(
                        0.5 * (us[ci] + us[ci + 1]),
                        0.5 * (vs[cj] + vs[cj + 1]),
                    ));
                    match centre {
                        Some(c) if sign_of(c) == sign_of(f00) => {
                            links.push((edges[0].unwrap(), edges[1].unwrap()));
                            links.push((edges[2].unwrap(), edges[3].unwrap()));
                        }
                        Some(_) => {
                            links.push((edges[0].unwrap(), edges[3].unwrap()));
                            links.push((edges[2].unwrap(), edges[1].unwrap()));
                        }
                        None => links.push((present[0], present[1])),
                    }
                }
                _ => {}
            }
        }
    }
    // Enclosed components: probe the centre and the four quarter centres of every monosign
    // cell (all four corner samples share one sign). A probe of the opposite sign means a
    // component hides inside the cell; refine that cell on a sub-lattice and run the same
    // edge-crossing logic there. Sub-lattice lines are built from the coarse array, with the
    // last line exactly the coarse endpoint, so two refined cells sharing a coarse edge bisect
    // identical arguments and their crossings on it merge by exact coordinate key. Refinement
    // propagates across every coarse edge that carries a fine crossing (below), so a neighbour
    // of a refined cell is refined too and the arc continues into it, until the refinement cap
    // stops the propagation; a refined cell can still miss a component that never contains one
    // of its probes or sub-lattice samples, and an open chain that ends away from the patch
    // boundary fails the whole trace with an internal validation error rather than returning a
    // section that silently stops.
    // Keyed by the exact bit patterns: two cells sharing a sub-lattice edge bisect
    // identical arguments, so their crossing coordinates are bitwise equal. Fine crossings
    // are keyed separately from the coarse grid's node IDs, so a component whose crossings
    // straddle the coarse/fine boundary can survive as more than one chain — a coarse chain
    // and a fine chain coexist — and is fitted as one curve per surviving chain.
    let mut fine_ids: HashMap<(bool, u64, u64), usize> = HashMap::new();
    let mut hidden_cells: Vec<(usize, usize)> = Vec::new();
    for ci in 0..nu - 1 {
        for cj in 0..nv - 1 {
            let f00 = grid[ci * nv + cj];
            let f10 = grid[(ci + 1) * nv + cj];
            let f11 = grid[(ci + 1) * nv + cj + 1];
            let f01 = grid[ci * nv + cj + 1];
            if sign_of(f00) != sign_of(f10)
                || sign_of(f10) != sign_of(f11)
                || sign_of(f11) != sign_of(f01)
            {
                continue;
            }
            let du = us[ci + 1] - us[ci];
            let dv = vs[cj + 1] - vs[cj];
            let probes = [
                (0.5, 0.5),
                (0.25, 0.25),
                (0.75, 0.25),
                (0.25, 0.75),
                (0.75, 0.75),
            ];
            let hidden = probes.iter().any(|(fu, fv)| {
                f_at(Point2::new(us[ci] + fu * du, vs[cj] + fv * dv))
                    .is_some_and(|c| sign_of(c) != sign_of(f00))
            });
            if hidden {
                hidden_cells.push((ci, cj));
            }
        }
    }
    // Refine each hidden cell, then propagate: any coarse edge that carries a fine crossing
    // pulls its neighbouring cell into the refinement set, because that neighbour bisects the
    // identical arguments on the shared edge, so the crossing nodes merge and the arc continues
    // into it instead of ending on an interior grid edge. The cap counts every refined cell,
    // propagated ones included; once the cap is reached, queued cells are skipped, so the
    // propagation stops and an arc can end on an interior grid edge there. A seam-crossing
    // arc can still end at a periodic seam: the fine nodes are keyed by exact parameter bits,
    // so seam-equivalent crossings stay distinct nodes (UNCERTAIN item 46).
    let mut refined: HashSet<(usize, usize)> = HashSet::new();
    let mut queue: Vec<(usize, usize)> = hidden_cells;
    while let Some((ci, cj)) = queue.pop() {
        if refined.contains(&(ci, cj)) || refined.len() >= MAX_REFINED_CELLS {
            continue;
        }
        refined.insert((ci, cj));
        let du = us[ci + 1] - us[ci];
        let dv = vs[cj + 1] - vs[cj];
        let mut us_f = Vec::with_capacity(SUBDIV + 1);
        let mut vs_f = Vec::with_capacity(SUBDIV + 1);
        for k in 0..SUBDIV {
            let t = k as f64 / SUBDIV as f64;
            us_f.push(us[ci] + du * t);
            vs_f.push(vs[cj] + dv * t);
        }
        us_f.push(us[ci + 1]);
        vs_f.push(vs[cj + 1]);
        let nf = us_f.len();
        let mut fg = vec![0.0; nf * nf];
        for i in 0..nf {
            for j in 0..nf {
                fg[i * nf + j] = f_at(Point2::new(us_f[i], vs_f[j])).ok_or(
                    GeomError::InternalValidation("tracer: surface evaluation failed"),
                )?;
            }
        }
        let mut hits = [false; 4];
        for i in 0..SUBDIV {
            for j in 0..SUBDIV {
                let f00 = fg[i * nf + j];
                let f10 = fg[(i + 1) * nf + j];
                let f11 = fg[(i + 1) * nf + j + 1];
                let f01 = fg[i * nf + j + 1];
                let mut edges: [Option<usize>; 4] = [None; 4];
                if sign_of(f00) != sign_of(f10) {
                    let uv = bisect_edge(&f_at, f00, f10, vs_f[j], true, us_f[i], us_f[i + 1]);
                    if let Some(uv) = uv {
                        let id = *fine_ids
                            .entry((true, vs_f[j].to_bits(), uv.x.to_bits()))
                            .or_insert_with(|| {
                                node_uv.push(uv);
                                adjacency.push(Vec::new());
                                node_uv.len() - 1
                            });
                        node_uv[id] = uv;
                        edges[0] = Some(id);
                    }
                }
                if sign_of(f10) != sign_of(f11) {
                    let uv = bisect_edge(&f_at, f10, f11, us_f[i + 1], false, vs_f[j], vs_f[j + 1]);
                    if let Some(uv) = uv {
                        let id = *fine_ids
                            .entry((false, us_f[i + 1].to_bits(), uv.y.to_bits()))
                            .or_insert_with(|| {
                                node_uv.push(uv);
                                adjacency.push(Vec::new());
                                node_uv.len() - 1
                            });
                        node_uv[id] = uv;
                        edges[1] = Some(id);
                    }
                }
                if sign_of(f01) != sign_of(f11) {
                    let uv = bisect_edge(&f_at, f01, f11, vs_f[j + 1], true, us_f[i], us_f[i + 1]);
                    if let Some(uv) = uv {
                        let id = *fine_ids
                            .entry((true, vs_f[j + 1].to_bits(), uv.x.to_bits()))
                            .or_insert_with(|| {
                                node_uv.push(uv);
                                adjacency.push(Vec::new());
                                node_uv.len() - 1
                            });
                        node_uv[id] = uv;
                        edges[2] = Some(id);
                    }
                }
                if sign_of(f00) != sign_of(f01) {
                    let uv = bisect_edge(&f_at, f00, f01, us_f[i], false, vs_f[j], vs_f[j + 1]);
                    if let Some(uv) = uv {
                        let id = *fine_ids
                            .entry((false, us_f[i].to_bits(), uv.y.to_bits()))
                            .or_insert_with(|| {
                                node_uv.push(uv);
                                adjacency.push(Vec::new());
                                node_uv.len() - 1
                            });
                        node_uv[id] = uv;
                        edges[3] = Some(id);
                    }
                }
                // Record which coarse edges of the cell carry a fine crossing.
                if edges[0].is_some() && j == 0 {
                    hits[0] = true;
                }
                if edges[1].is_some() && i + 1 == SUBDIV {
                    hits[1] = true;
                }
                if edges[2].is_some() && j + 1 == SUBDIV {
                    hits[2] = true;
                }
                if edges[3].is_some() && i == 0 {
                    hits[3] = true;
                }
                // Pair the crossings exactly as the coarse pass does.
                let present: Vec<usize> = edges.iter().flatten().copied().collect();
                match present.len() {
                    2 => links.push((present[0], present[1])),
                    4 => {
                        let centre = f_at(Point2::new(
                            0.5 * (us_f[i] + us_f[i + 1]),
                            0.5 * (vs_f[j] + vs_f[j + 1]),
                        ));
                        match centre {
                            Some(c) if sign_of(c) == sign_of(f00) => {
                                links.push((edges[0].unwrap(), edges[1].unwrap()));
                                links.push((edges[2].unwrap(), edges[3].unwrap()));
                            }
                            Some(_) => {
                                links.push((edges[0].unwrap(), edges[3].unwrap()));
                                links.push((edges[2].unwrap(), edges[1].unwrap()));
                            }
                            None => links.push((present[0], present[1])),
                        }
                    }
                    _ => {}
                }
            }
        }
        if hits[0] && cj > 0 {
            queue.push((ci, cj - 1));
        }
        if hits[1] && ci + 1 < nu - 1 {
            queue.push((ci + 1, cj));
        }
        if hits[2] && cj + 1 < nv - 1 {
            queue.push((ci, cj + 1));
        }
        if hits[3] && ci > 0 {
            queue.push((ci - 1, cj));
        }
    }
    for (a, b) in links {
        adjacency[a].push(b);
        adjacency[b].push(a);
    }
    // Chain the nodes into ordered loops (or open chains when the section ends on the
    // patch boundary of a non-periodic surface).
    let mut visited = vec![false; node_uv.len()];
    let mut chains: Vec<(Vec<usize>, bool)> = Vec::new();
    for start in 0..node_uv.len() {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut chain = vec![start];
        let mut cur = start;
        while let Some(&nx) = adjacency[cur].iter().find(|n| !visited[**n]) {
            visited[nx] = true;
            chain.push(nx);
            cur = nx;
        }
        // The chain closes only when the walk can return to its start without reusing the
        // edge it left on: a chain of three or more nodes closes whenever its last node links
        // back to the start; a two-node chain closes only when the two nodes are joined by two
        // parallel edges (a lens), never by the single edge the walk just traversed.
        let closing = adjacency[cur].iter().filter(|n| **n == start).count();
        let closed = cur != start && ((chain.len() >= 3 && closing >= 1) || closing >= 2);
        if !closed {
            // Prepend the backward arm. The walk can be empty when `start` is already a
            // chain endpoint (nothing unvisited lies behind it): nothing is prepended and
            // the open chain then starts at that already-registered node (UNCERTAIN item
            // 38).
            let mut front = Vec::new();
            let mut cur = start;
            while let Some(&nx) = adjacency[cur].iter().find(|n| !visited[**n]) {
                visited[nx] = true;
                front.push(nx);
                cur = nx;
            }
            front.reverse();
            chain.splice(0..0, front);
        }
        chains.push((chain, closed));
    }
    // An open chain must end on the patch boundary: an endpoint on an interior grid line
    // means the section continues into a cell that was never refined, so the trace is
    // incomplete and the whole trace fails with `InternalValidation` rather than returning a
    // section that silently stops.
    for (chain, closed) in &chains {
        if *closed || chain.len() < 2 {
            continue;
        }
        let endpoints = [chain[0], chain[chain.len() - 1]];
        for end in endpoints {
            let uv = node_uv[end];
            let on_u = !period_u && (uv.x == us[0] || uv.x == us[nu - 1]);
            let on_v = !period_v && (uv.y == vs[0] || uv.y == vs[nv - 1]);
            if !on_u && !on_v {
                return Err(GeomError::InternalValidation(
                    "tracer: open section ends away from the surface boundary",
                ));
            }
        }
    }
    // Deduplicate consecutive coincident seeds within each chain (near-tangential double
    // crossings); the check is per-chain, so coincident seeds from different chains — e.g.
    // the coarse and fine chains of one component — are not merged. Then map the surviving
    // seeds to world-space points.
    let mut loops: Vec<(Vec<Point2>, Vec<Point3>, bool)> = Vec::new();
    for (chain, closed) in chains {
        let mut uvs: Vec<Point2> = Vec::with_capacity(chain.len());
        for &id in &chain {
            let uv = node_uv[id];
            if uvs.last().is_some_and(|p| p.distance_to(uv) <= 1e-12) {
                continue;
            }
            uvs.push(uv);
        }
        if uvs.len() < 2 {
            continue;
        }
        let mut pts = Vec::with_capacity(uvs.len());
        for uv in &uvs {
            pts.push(
                surface
                    .evaluate(*uv, 0)
                    .map(|d| d.point)
                    .map_err(|_| GeomError::InternalValidation("tracer: seed evaluation failed"))?,
            );
        }
        loops.push((uvs, pts, closed));
    }
    let (k0, k1) = TRACER_SECTION_KNOT_RANGE;
    let mut curves: Vec<NurbsCurve3> = Vec::with_capacity(loops.len());
    for (_, pts, closed) in &loops {
        curves.push(
            hermite_fit(pts, *closed)
                .ok_or(GeomError::InternalValidation("tracer: curve fit failed"))?,
        );
    }
    // The measured deviation of a fitted point: the point is projected onto the section (the
    // plane constraint plus the closest-point condition, seeded at the closest surface
    // parameter) and the distance to the returned iterate is measured. Newton updates can
    // leave the span and the final return checks only the plane residual, so the iterate is
    // not certified to be the section's closest point; proximity to the plane and to the
    // surface separately can greatly understate the distance to their intersection when the
    // two meet at a shallow angle; when the projection returns no point the measure falls back
    // to the larger of those two weaker bounds rather than certify nothing.
    let measure = |p: Point3| -> f64 {
        let fallback = normal.dot(p - origin).abs().max(distance(p));
        let projected = surface
            .parameter_at_point(p)
            .ok()
            .and_then(|seed| project_onto_section(surface, origin, normal, p, seed));
        match projected {
            Some((q, _)) => (p - q).length(),
            None => fallback,
        }
    };
    // Refine: for every span whose fitted midpoint measures further than the refinement
    // target under `measure` (the distance to the returned projection iterate when the
    // projection returns a point, the larger of the plane and surface distances otherwise),
    // insert the point the projection of the span's fitted midpoint — the evaluated point
    // the error was
    // measured at — reaches, and re-fit; when that projection fails, the surface point at the
    // seed `S(mid)` projected from the same seed is the fallback (the call site below spells
    // both paths out). The projection is seeded at the span's parameter midpoint (unwrapped
    // across periodic seams), the iteration's initial point inside the span's parameter
    // region — the seed's span locality is the reason for the choice: projecting the spatial
    // curve midpoint from a seed outside the span can converge to another part of the loop.
    let period_u = surface.period_u();
    let period_v = surface.period_v();
    for _round in 0..MAX_REFINE_ROUNDS {
        let mut insertions: Vec<(usize, usize, Point2)> = Vec::new();
        let mut worst: f64 = 0.0;
        for (li, curve) in curves.iter().enumerate() {
            let (uvs, pts, closed) = &loops[li];
            let n = pts.len();
            let segs = if *closed { n } else { n - 1 };
            let mut chords = vec![0.0; segs];
            for i in 0..segs {
                chords[i] = (pts[(i + 1) % n] - pts[i]).length();
            }
            let total: f64 = chords.iter().sum();
            if total <= 0.0 {
                continue;
            }
            let mut acc = 0.0;
            for si in 0..segs {
                let t0 = acc;
                acc += chords[si] / total;
                let tm = k0 + (k1 - k0) * 0.5 * (t0 + acc);
                let p = curve
                    .evaluate(tm, 0)
                    .map(|d| d.point)
                    .unwrap_or(Point3::ORIGIN);
                let err = measure(p);
                worst = worst.max(err);
                if err <= REFINE_TARGET || pts.len() >= MAX_LOOP_POINTS {
                    continue;
                }
                let next = (si + 1) % n;
                let mut du = uvs[next].x - uvs[si].x;
                let mut dv = uvs[next].y - uvs[si].y;
                if let Some(pu) = period_u
                    && du.abs() > 0.5 * pu
                {
                    du -= du.signum() * pu;
                }
                if let Some(pv) = period_v
                    && dv.abs() > 0.5 * pv
                {
                    dv -= dv.signum() * pv;
                }
                let mid = Point2::new(uvs[si].x + 0.5 * du, uvs[si].y + 0.5 * dv);
                // Project the fitted curve's midpoint `p` — the point where the error was just
                // measured — onto the section, seeded at the parameter midpoint `mid`. When
                // that projection fails, fall back to the surface point at the seed, `S(mid)`,
                // projected from the same seed: `p` is the target that carries the measured
                // error, while on curved spans `S(mid)` deviates from the fitted curve and its
                // projection does not close the gap at `p`.
                if let Some((_, quv)) = project_onto_section(surface, origin, normal, p, mid) {
                    insertions.push((li, si, quv));
                } else if let Ok(target) = surface.evaluate(mid, 0)
                    && let Some((_, quv)) =
                        project_onto_section(surface, origin, normal, target.point, mid)
                {
                    insertions.push((li, si, quv));
                }
            }
        }
        // Early exits: the target is reached (every sampled midpoint error within it), or no
        // further insertion is possible (projections failed or the seed cap is reached).
        if worst <= REFINE_TARGET || insertions.is_empty() {
            break;
        }
        insertions.sort_by(|a, b| b.0.cmp(&a.0).then(b.1.cmp(&a.1)));
        for (li, si, uv) in insertions {
            let p = surface.evaluate(uv, 0).map(|d| d.point).map_err(|_| {
                GeomError::InternalValidation("tracer: inserted seed evaluation failed")
            })?;
            loops[li].0.insert(si + 1, uv);
            loops[li].1.insert(si + 1, p);
        }
        for (li, curve) in curves.iter_mut().enumerate() {
            let (_, pts, closed) = &loops[li];
            *curve = hermite_fit(pts, *closed)
                .ok_or(GeomError::InternalValidation("tracer: curve fit failed"))?;
        }
    }
    // The loop can end on its target, on stagnating insertions or on the round cap; a fit
    // that exited before reaching the target can still pass this separate acceptance check,
    // the only enforcement of the documented fit tolerance: a fit over the tolerance is an
    // error instead of a silently loose section.
    validate_fit(&measure, &loops, &curves)?;
    Ok(curves)
}

/// Re-measures every span of every fitted curve — the caller's `measure` gives a point's
/// deviation, which for the tracer's own measure is the distance to the returned projection
/// iterate when the projection returns a point and the larger of the plane and surface
/// distances otherwise — and requires the worst deviation to sit within
/// [`TRACER_FIT_TOLERANCE`]. A span whose midpoint already sits in
/// the upper half of the tolerance is re-checked at its quarter points. The check is a
/// sampled acceptance criterion: a bulge between the sampled points can still escape it. The
/// refinement loop stops on its (tighter) target, on stagnating insertions or on the round
/// cap; each fit it produces is measured inside the loop at the start of the next round,
/// except the last re-fit when the round cap ends the loop right after it. This is the single
/// enforcement of the fit tolerance on every stopping path.
fn validate_fit(
    measure: &dyn Fn(Point3) -> f64,
    loops: &[(Vec<Point2>, Vec<Point3>, bool)],
    curves: &[NurbsCurve3],
) -> Result<(), GeomError> {
    let (k0, k1) = TRACER_SECTION_KNOT_RANGE;
    let mut worst: f64 = 0.0;
    for (li, curve) in curves.iter().enumerate() {
        let (_, pts, closed) = &loops[li];
        let n = pts.len();
        let segs = if *closed { n } else { n - 1 };
        let mut chords = vec![0.0; segs];
        for i in 0..segs {
            chords[i] = (pts[(i + 1) % n] - pts[i]).length();
        }
        let total: f64 = chords.iter().sum();
        if total <= 0.0 {
            continue;
        }
        let mut acc = 0.0;
        for &chord in &chords {
            let t0 = acc;
            acc += chord / total;
            let tm = k0 + (k1 - k0) * 0.5 * (t0 + acc);
            let p = curve.evaluate(tm, 0).map(|d| d.point).map_err(|_| {
                GeomError::InternalValidation("tracer: fitted curve evaluation failed")
            })?;
            let err = measure(p);
            worst = worst.max(err);
            if err > 0.5 * TRACER_FIT_TOLERANCE {
                for f in [0.25_f64, 0.75_f64] {
                    let tq = k0 + (k1 - k0) * (t0 + f * (acc - t0));
                    let q = curve.evaluate(tq, 0).map(|d| d.point).map_err(|_| {
                        GeomError::InternalValidation("tracer: fitted curve evaluation failed")
                    })?;
                    worst = worst.max(measure(q));
                }
            }
        }
    }
    if worst > TRACER_FIT_TOLERANCE {
        return Err(GeomError::InternalValidation(
            "tracer: section fit outside tolerance",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    /// A degree-1 NURBS line on the tracer's knot range `[0, 1]`.
    fn line(a: Point3, b: Point3) -> NurbsCurve3 {
        NurbsCurve3::create_non_rational(&[a, b], 1, &[0.0, 0.0, 1.0, 1.0], false).unwrap()
    }

    /// Distance from a point to the radius-1 cylindrical surface about the x-axis
    /// (`y² + z² = 1`), the surface the fits below are measured against.
    fn cylinder_distance(pt: Point3) -> f64 {
        ((pt.y * pt.y + pt.z * pt.z).sqrt() - 1.0).abs()
    }

    /// The final validation accepts a fit that sits on the section: the plane `z = 0`
    /// through the cylinder axis cuts the generator `y = 1, z = 0`, and the fitted line
    /// below is exactly that generator.
    #[test]
    fn validate_fit_accepts_a_curve_on_the_section() {
        let pts = vec![p(0.0, 1.0, 0.0), p(1.0, 1.0, 0.0)];
        let uvs = vec![Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)];
        let loops = vec![(uvs, pts, false)];
        let curves = vec![line(p(0.0, 1.0, 0.0), p(1.0, 1.0, 0.0))];
        validate_fit(&cylinder_distance, &loops, &curves).unwrap();
    }

    /// A fit whose span midpoints sit away from the section is reported as an error rather
    /// than returned as `Ok` (the refine loop's round cap used to hide exactly this case).
    #[test]
    fn validate_fit_rejects_a_curve_off_the_section() {
        let pts = vec![p(0.0, 1.0, 0.0), p(1.0, 1.0, 0.0)];
        let uvs = vec![Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)];
        let loops = vec![(uvs, pts, false)];
        // The fitted line drifts to y = 2 at the far end: its midpoint (0.5, 1.5, 0) is
        // 0.5 away from the cylinder surface.
        let curves = vec![line(p(0.0, 1.0, 0.0), p(1.0, 2.0, 0.0))];
        assert!(matches!(
            validate_fit(&cylinder_distance, &loops, &curves),
            Err(GeomError::InternalValidation(_))
        ));
    }

    /// The quarter-point re-check samples the quarter points of the span under review, so a
    /// fit that bulges off the section only at a later span's quarter points is rejected.
    /// The validator used to halve the quarter-point parameter: on the span [0.5, 1] it
    /// sampled 0.3125 and 0.4375 instead of 0.625 and 0.875, and this curve — on the
    /// section at both of the wrong samples — passed the gate.
    #[test]
    fn validate_fit_rejects_an_off_section_quarter_point() {
        // Three collinear points: two equal chords covering the normalised [0, 0.5] and
        // [0.5, 1], which map to the same parameter spans (the knot range is [0, 1]).
        let pts = vec![p(0.0, 1.0, 0.0), p(0.5, 1.0, 0.0), p(1.0, 1.0, 0.0)];
        let uvs = vec![
            Point2::new(0.0, 0.0),
            Point2::new(0.5, 0.0),
            Point2::new(1.0, 0.0),
        ];
        let loops = vec![(uvs, pts, false)];
        // Flat on [0, 0.5], then rising to y = 1 + 1.6e-6 at t = 1. The second span's
        // midpoint (t = 0.75) sits 8e-7 from the cylinder — inside the 1e-6 tolerance but
        // above its half, so the quarter re-check fires — and the quarter point t = 0.875
        // sits 1.2e-6 away: over tolerance, while t = 0.625 (4e-7) and the two halved
        // samples (0 on-section) are not.
        let curves = vec![
            NurbsCurve3::create_non_rational(
                &[
                    p(0.0, 1.0, 0.0),
                    p(0.5, 1.0, 0.0),
                    p(1.0, 1.0 + 1.6e-6, 0.0),
                ],
                1,
                &[0.0, 0.0, 0.5, 1.0, 1.0],
                false,
            )
            .unwrap(),
        ];
        assert!(matches!(
            validate_fit(&cylinder_distance, &loops, &curves),
            Err(GeomError::InternalValidation(_))
        ));
    }
}
