//! Plane sections traced numerically over a surface.
//!
//! The analytic section paths cover the special planes (perpendicular to the surface axis,
//! containing it, or bitangent Villarceau planes of a torus). Any other plane is routed here.
//!
//! The section is the zero set of `F(u, v) = n·(S(u, v) − o)`. It is seeded from three
//! sources, in this order: seeds the caller supplies (for a torus, the plane's cuts with the
//! outer equator in ascending equator angle), the zero crossings of `F` on the edges of a
//! sample grid over the parameter range, and one seed beside every extremum of `F` whose
//! value has the sign opposite to the surrounding section (so a closed component smaller
//! than a grid cell is still found; a plane that only touches the surface there gives
//! nothing). Each seed not yet covered by a traced curve starts a curve: the section is
//! marched from the seed along `n × N`, `N` the surface normal, until it closes back onto the
//! seed or leaves the parameter range (an open curve is then completed by marching backwards
//! from the seed). The marching works on unwrapped parameters, so a periodic seam is never a
//! boundary.
//!
//! Each curve is a C1 cubic Hermite NURBS through the marched points with their exact
//! section tangents, parameterised by cumulative chord length from 0. Spans are refined by
//! inserting section points until every sampled deviation is within the fit tolerance
//! [`tracer_fit_tolerance`] of the largest curvature at the interpolation points.

use cw_math::eval::{CurveEvaluator, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{Interval, Point2, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::conventions::tracer_fit_tolerance;
use crate::error::GeomError;

/// Grid points per direction of the seeding grid.
const GRID_POINTS: usize = 65;

/// Offset applied to the sample grid in every periodic direction, so a section through a
/// grid point does not make the crossings depend on rounding at seam-equivalent parameters.
const GRID_OFFSET: f64 = 0.3;

/// Largest turn of the section tangent over one marching step (radians).
const MAX_TURN: f64 = 0.1;

/// Smallest marching step relative to the size of the parameter patch in space before the
/// march gives up.
const MIN_STEP_FRACTION: f64 = 1e-12;

/// Upper bound on marched points per curve and on refinement rounds per curve.
const MAX_CURVE_POINTS: usize = 200_000;
const MAX_REFINE_ROUNDS: usize = 40;

/// Value of `F` within which a point is on the plane, and within which an extremum of `F` is
/// a point contact (which gives no seed).
const ON_PLANE: f64 = 1e-10;

/// A point of the section with its (unwrapped) surface parameters.
#[derive(Clone, Copy, Debug)]
struct SectionPoint {
    p: Point3,
    uv: Point2,
}

/// The plane section problem over one surface.
struct Section<'a, E> {
    surface: &'a E,
    origin: Point3,
    normal: Vector3,
    ur: Interval,
    vr: Interval,
    pu: Option<f64>,
    pv: Option<f64>,
}

#[inline]
fn wrap(x: f64, start: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) => start + (x - start).rem_euclid(p),
        None => x,
    }
}

/// `x` wrapped into `(−p/2, p/2]` for a periodic direction, unchanged otherwise.
#[inline]
fn wrap_delta(x: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) => x - p * (x / p).round(),
        None => x,
    }
}

impl<E: SurfaceEvaluator> Section<'_, E> {
    fn wrapped(&self, uv: Point2) -> Point2 {
        Point2::new(
            wrap(uv.x, self.ur.start, self.pu),
            wrap(uv.y, self.vr.start, self.pv),
        )
    }

    fn inside(&self, uv: Point2) -> bool {
        (self.pu.is_some() || (uv.x >= self.ur.start && uv.x <= self.ur.end))
            && (self.pv.is_some() || (uv.y >= self.vr.start && uv.y <= self.vr.end))
    }

    fn eval(&self, uv: Point2, order: usize) -> Option<SurfaceDerivatives> {
        let d = self.surface.evaluate(self.wrapped(uv), order).ok()?;
        d.point.x.is_finite().then_some(d)
    }

    fn f(&self, uv: Point2) -> Option<f64> {
        self.eval(uv, 0)
            .map(|d| self.normal.dot(d.point - self.origin))
    }

    /// The unit section tangent `n × N` at `uv` in space, and the parameter rate that moves
    /// along it at unit speed.
    fn tangent(&self, uv: Point2) -> Option<(Vector3, Point2)> {
        let d = self.eval(uv, 1)?;
        let ns = self.surface.normal_at_parameter(self.wrapped(uv)).ok()?;
        let t = self.normal.cross(ns);
        let len = t.length();
        if len.is_nan() || len <= 1e-12 {
            return None;
        }
        let t = t / len;
        let (g11, g12, g22) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
        let (b1, b2) = (d.du.dot(t), d.dv.dot(t));
        let det = g11 * g22 - g12 * g12;
        if det.is_nan() || det == 0.0 {
            return None;
        }
        Some((
            t,
            Point2::new((b1 * g22 - b2 * g12) / det, (g11 * b2 - g12 * b1) / det),
        ))
    }

    /// Newton projection of `target` onto the section, starting at `uv`: the plane
    /// constraint `F = 0` and the closest-point condition that `S − target` is perpendicular
    /// to the section tangent.
    fn project(&self, target: Point3, mut uv: Point2) -> Option<SectionPoint> {
        let n = self.normal;
        let residual = |d: &SurfaceDerivatives| {
            let fu = n.dot(d.du);
            let fv = n.dot(d.dv);
            let f = n.dot(d.point - self.origin);
            let g = (d.point - target).dot(d.du * fv - d.dv * fu);
            (f, g)
        };
        for _ in 0..50 {
            let d = self.eval(uv, 2)?;
            let fu = n.dot(d.du);
            let fv = n.dot(d.dv);
            let (f, g) = residual(&d);
            let tangent = d.du * fv - d.dv * fu;
            let diff = d.point - target;
            let (duu, duv, dvv) = (n.dot(d.duu), n.dot(d.duv), n.dot(d.dvv));
            let dadu = d.du * duv + d.duu * fv - d.dv * duu - d.duv * fu;
            let dadv = d.du * dvv + d.duv * fv - d.dv * duv - d.dvv * fu;
            let (j11, j12) = (fu, fv);
            let j21 = d.du.dot(tangent) + diff.dot(dadu);
            let j22 = d.dv.dot(tangent) + diff.dot(dadv);
            let det = j11 * j22 - j12 * j21;
            if !det.is_finite() || det.abs() < 1e-300 {
                return None;
            }
            let su = (-f * j22 + g * j12) / det;
            let sv = (-j11 * g + j21 * f) / det;
            if f.abs() <= ON_PLANE * 1e-2 && su.hypot(sv) <= 1e-14 * (1.0 + uv.x.hypot(uv.y)) {
                break;
            }
            let merit = f * f + g * g;
            let mut scale = 1.0;
            let mut moved = false;
            for _ in 0..30 {
                let next = Point2::new(uv.x + scale * su, uv.y + scale * sv);
                if let Some(nd) = self.eval(next, 1) {
                    let (nf, ng) = residual(&nd);
                    if nf * nf + ng * ng < merit {
                        uv = next;
                        moved = true;
                        break;
                    }
                }
                scale *= 0.5;
            }
            if !moved {
                break;
            }
        }
        let d = self.eval(uv, 0)?;
        (n.dot(d.point - self.origin).abs() <= ON_PLANE).then_some(SectionPoint { p: d.point, uv })
    }

    /// The section point on the parameter line where coordinate `dim` (0 for u, 1 for v)
    /// equals `value`, by Newton on the other coordinate from `guess`.
    fn on_boundary(&self, dim: usize, value: f64, guess: f64) -> Option<SectionPoint> {
        let at = |t: f64| {
            if dim == 0 {
                Point2::new(value, t)
            } else {
                Point2::new(t, value)
            }
        };
        let mut t = guess;
        for _ in 0..50 {
            let d = self.eval(at(t), 1)?;
            let f = self.normal.dot(d.point - self.origin);
            if f.abs() <= ON_PLANE * 1e-2 {
                break;
            }
            let df = self.normal.dot(if dim == 0 { d.dv } else { d.du });
            if df.is_nan() || df == 0.0 {
                return None;
            }
            t -= f / df;
        }
        let uv = at(t);
        if !self.inside(uv) {
            return None;
        }
        let d = self.eval(uv, 0)?;
        (self.normal.dot(d.point - self.origin).abs() <= ON_PLANE)
            .then_some(SectionPoint { p: d.point, uv })
    }
}

/// How a march ended.
enum MarchEnd {
    /// Back at the starting point: the last point is followed by the start.
    Closed,
    /// At the boundary of the parameter range: the last point is on it.
    Boundary,
}

/// Marches the section from `start` along `sign·(n × N)`. The returned points start with
/// `start`.
fn march<E: SurfaceEvaluator>(
    sec: &Section<'_, E>,
    start: SectionPoint,
    sign: f64,
    scale: f64,
    closable: bool,
) -> Result<(Vec<SectionPoint>, MarchEnd), GeomError> {
    let fail = GeomError::InternalValidation("tracer: the section could not be followed");
    let h_min = scale * MIN_STEP_FRACTION;
    let h_max = scale * 0.05;
    let mut h = h_max * 0.01;
    let mut pts = vec![start];
    let mut travelled = 0.0;
    let mut cur = start;
    loop {
        if pts.len() > MAX_CURVE_POINTS {
            return Err(fail);
        }
        let (t, w) = sec.tangent(cur.uv).ok_or(fail)?;
        let (t, w) = (t * sign, Point2::new(w.x * sign, w.y * sign));
        // Closing: the next step would pass the start.
        if closable && travelled > 4.0 * h {
            let to_start = start.p - cur.p;
            let along = to_start.dot(t);
            if along > 0.0 && along <= 1.5 * h && (to_start - t * along).length() <= 0.25 * h {
                return Ok((pts, MarchEnd::Closed));
            }
        }
        let mut accepted = None;
        while accepted.is_none() {
            if h < h_min {
                return Err(fail);
            }
            let guess = Point2::new(cur.uv.x + w.x * h, cur.uv.y + w.y * h);
            if !sec.inside(guess) {
                // The step leaves the parameter range: end on the boundary when the section
                // reaches it, otherwise take a shorter step.
                let mut hb = h;
                let mut hit = None;
                for (dim, (x, rate, range, period)) in [
                    (cur.uv.x, w.x, sec.ur, sec.pu),
                    (cur.uv.y, w.y, sec.vr, sec.pv),
                ]
                .into_iter()
                .enumerate()
                {
                    if period.is_some() || rate == 0.0 {
                        continue;
                    }
                    let bound = if rate > 0.0 { range.end } else { range.start };
                    let hd = (bound - x) / rate;
                    if hd >= 0.0 && hd <= hb {
                        hb = hd;
                        hit = Some((dim, bound));
                    }
                }
                if let Some((dim, bound)) = hit {
                    let other = if dim == 0 {
                        cur.uv.y + w.y * hb
                    } else {
                        cur.uv.x + w.x * hb
                    };
                    if let Some(b) = sec.on_boundary(dim, bound, other)
                        && b.p.distance_to(cur.p) <= 2.0 * h
                    {
                        if b.p.distance_to(cur.p) > 0.0 {
                            pts.push(b);
                        }
                        return Ok((pts, MarchEnd::Boundary));
                    }
                }
                h *= 0.5;
                continue;
            }
            let target = cur.p + t * h;
            match sec.project(target, guess) {
                Some(q)
                    if sec.inside(q.uv)
                        && q.p.distance_to(target) <= 0.5 * h
                        && (q.p - cur.p).dot(t) > 0.25 * h =>
                {
                    match sec.tangent(q.uv) {
                        Some((tq, _)) if (tq * sign).dot(t) >= MAX_TURN.cos() => accepted = Some(q),
                        _ => h *= 0.5,
                    }
                }
                _ => h *= 0.5,
            }
        }
        let q = accepted.unwrap_or_else(|| unreachable!());
        travelled += q.p.distance_to(cur.p);
        pts.push(q);
        cur = q;
        h = (h * 1.5).min(h_max);
    }
}

/// The curvature of the circle through three points (0 when they are collinear).
fn curvature3(a: Point3, b: Point3, c: Point3) -> f64 {
    let (ab, bc, ca) = (b - a, c - b, a - c);
    let denom = ab.length() * bc.length() * ca.length();
    if denom > 0.0 {
        2.0 * ab.cross(bc).length() / denom
    } else {
        0.0
    }
}

/// The C1 cubic Hermite NURBS through `pts` with the unit section tangents `tangents`,
/// parameterised by cumulative chord length from 0; a closed curve returns to the first point.
pub(crate) fn hermite(pts: &[Point3], tangents: &[Vector3], closed: bool) -> Option<NurbsCurve3> {
    let n = pts.len();
    let segs = if closed { n } else { n.checked_sub(1)? };
    if segs < 1 {
        return None;
    }
    let mut knots = vec![0.0; 4];
    let mut cps = Vec::with_capacity(3 * segs + 1);
    let mut t = 0.0;
    for i in 0..segs {
        let j = (i + 1) % n;
        let chord = pts[j].distance_to(pts[i]);
        if chord.is_nan() || chord <= 0.0 {
            return None;
        }
        cps.push(pts[i]);
        cps.push(pts[i] + tangents[i] * (chord / 3.0));
        cps.push(pts[j] - tangents[j] * (chord / 3.0));
        t += chord;
        if i + 1 < segs {
            knots.extend_from_slice(&[t, t, t]);
        }
    }
    cps.push(pts[if closed { 0 } else { n - 1 }]);
    knots.extend_from_slice(&[t, t, t, t]);
    NurbsCurve3::create_non_rational(&cps, 3, &knots, false).ok()
}

/// Fits the marched points, refining spans until every sampled deviation from the section is
/// within the fit tolerance.
fn fit<E: SurfaceEvaluator>(
    sec: &Section<'_, E>,
    mut pts: Vec<SectionPoint>,
    closed: bool,
) -> Result<NurbsCurve3, GeomError> {
    let fail = GeomError::InternalValidation("tracer: the section fit did not converge");
    for _ in 0..MAX_REFINE_ROUNDS {
        let n = pts.len();
        let mut tangents = Vec::with_capacity(n);
        for (i, sp) in pts.iter().enumerate() {
            let t = match sec.tangent(sp.uv) {
                Some((t, _)) => t,
                // At an open end the tangent can fail; use the chord.
                None if i + 1 < n => (pts[i + 1].p - sp.p).normalized(),
                None => (sp.p - pts[i - 1].p).normalized(),
            };
            tangents.push(t);
        }
        // Keep the tangents pointing along the march.
        for i in 0..n {
            let chord = if i + 1 < n {
                pts[i + 1].p - pts[i].p
            } else if closed {
                pts[0].p - pts[i].p
            } else {
                pts[i].p - pts[i - 1].p
            };
            if tangents[i].dot(chord) < 0.0 {
                tangents[i] = -tangents[i];
            }
        }
        let p3s: Vec<Point3> = pts.iter().map(|s| s.p).collect();
        let curve = hermite(&p3s, &tangents, closed).ok_or(fail)?;
        let mut kmax: f64 = 0.0;
        for i in 0..n {
            let (a, c) = if closed {
                (p3s[(i + n - 1) % n], p3s[(i + 1) % n])
            } else if i == 0 || i + 1 == n {
                continue;
            } else {
                (p3s[i - 1], p3s[i + 1])
            };
            kmax = kmax.max(curvature3(a, p3s[i], c));
        }
        let tol = tracer_fit_tolerance(kmax);
        let knots = curve.knots();
        let segs = if closed { n } else { n - 1 };
        let mut inserts: Vec<(usize, SectionPoint)> = Vec::new();
        for i in 0..segs {
            let (t0, t1) = (knots[3 + 3 * i], knots[6 + 3 * i]);
            let j = (i + 1) % n;
            let duv = Point2::new(
                wrap_delta(pts[j].uv.x - pts[i].uv.x, sec.pu),
                wrap_delta(pts[j].uv.y - pts[i].uv.y, sec.pv),
            );
            let mut worst: f64 = 0.0;
            let mut mid = None;
            for f in [0.25, 0.5, 0.75] {
                let q = curve.point_at(t0 + (t1 - t0) * f).map_err(|_| fail)?;
                let seed = Point2::new(pts[i].uv.x + duv.x * f, pts[i].uv.y + duv.y * f);
                let on = sec.project(q, seed).ok_or(fail)?;
                worst = worst.max(on.p.distance_to(q));
                if f == 0.5 {
                    mid = Some(on);
                }
            }
            if worst > tol {
                inserts.push((i, mid.unwrap_or_else(|| unreachable!())));
            }
        }
        if inserts.is_empty() {
            return Ok(curve);
        }
        for (i, sp) in inserts.into_iter().rev() {
            pts.insert(i + 1, sp);
        }
    }
    Err(fail)
}

/// Traces the section of the plane through `origin` with unit normal `normal` against
/// `surface`, as one cubic NURBS curve per component. `first_seeds` are section parameters
/// tried first, in order: a curve through one of them starts there, and the curves come in
/// the order of the seeds they start from.
///
/// # Errors
/// [`GeomError::InternalValidation`] when the parameter range is unbounded in a non-periodic
/// direction, or a section cannot be followed or fitted.
pub(crate) fn trace_section<E: SurfaceEvaluator>(
    surface: &E,
    origin: Point3,
    normal: Vector3,
    first_seeds: &[Point2],
) -> Result<Vec<NurbsCurve3>, GeomError> {
    let ur = surface.u_range();
    let vr = surface.v_range();
    if !(ur.start.is_finite() && ur.end.is_finite() && vr.start.is_finite() && vr.end.is_finite()) {
        return Err(GeomError::InternalValidation(
            "tracer: unbounded parameter range",
        ));
    }
    let sec = Section {
        surface,
        origin,
        normal,
        ur,
        vr,
        pu: surface.period_u(),
        pv: surface.period_v(),
    };
    // The sample grid, offset in periodic directions.
    let axis = |r: Interval, periodic: bool| -> Vec<f64> {
        let off = if periodic { GRID_OFFSET } else { 0.0 };
        (0..GRID_POINTS)
            .map(|i| r.start + off + (r.end - r.start) * i as f64 / (GRID_POINTS - 1) as f64)
            .collect()
    };
    let us = axis(ur, sec.pu.is_some());
    let vs = axis(vr, sec.pv.is_some());
    let mut grid = vec![0.0; GRID_POINTS * GRID_POINTS];
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (i, &u) in us.iter().enumerate() {
        for (j, &v) in vs.iter().enumerate() {
            let d = sec
                .eval(Point2::new(u, v), 0)
                .ok_or(GeomError::InternalValidation(
                    "tracer: surface evaluation failed",
                ))?;
            grid[i * GRID_POINTS + j] = normal.dot(d.point - origin);
            lo = Point3::new(
                lo.x.min(d.point.x),
                lo.y.min(d.point.y),
                lo.z.min(d.point.z),
            );
            hi = Point3::new(
                hi.x.max(d.point.x),
                hi.y.max(d.point.y),
                hi.z.max(d.point.z),
            );
        }
    }
    let scale = hi.distance_to(lo).max(1e-300);
    let g = |i: usize, j: usize| grid[i * GRID_POINTS + j];

    let mut seeds: Vec<SectionPoint> = Vec::new();
    for &uv in first_seeds {
        if let Some(d) = sec.eval(uv, 0) {
            seeds.push(SectionPoint { p: d.point, uv });
        }
    }
    // Zero crossings on grid edges, bisected.
    let bisect = |a: Point2, b: Point2, fa: f64| -> Option<SectionPoint> {
        let (mut a, mut b, mut fa) = (a, b, fa);
        for _ in 0..80 {
            let m = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
            let fm = sec.f(m)?;
            if (fm < 0.0) == (fa < 0.0) {
                a = m;
                fa = fm;
            } else {
                b = m;
            }
        }
        let uv = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        let d = sec.eval(uv, 0)?;
        (normal.dot(d.point - origin).abs() <= ON_PLANE).then_some(SectionPoint { p: d.point, uv })
    };
    for i in 0..GRID_POINTS {
        for j in 0..GRID_POINTS {
            let here = Point2::new(us[i], vs[j]);
            let f0 = g(i, j);
            for (ni, nj) in [(i + 1, j), (i, j + 1)] {
                if ni >= GRID_POINTS || nj >= GRID_POINTS {
                    continue;
                }
                let f1 = g(ni, nj);
                if (f0 < 0.0) != (f1 < 0.0)
                    && let Some(s) = bisect(here, Point2::new(us[ni], vs[nj]), f0)
                {
                    seeds.push(s);
                }
            }
        }
    }
    // Extrema of F: a closed component around an extremum whose value is not on the plane
    // is seeded on the quadratic model's zero along a Hessian eigenvector.
    for (i, &ui) in us.iter().enumerate() {
        for (j, &vj) in vs.iter().enumerate() {
            let f0 = g(i, j);
            let mut is_max = true;
            let mut is_min = true;
            for di in [-1i64, 0, 1] {
                for dj in [-1i64, 0, 1] {
                    if di == 0 && dj == 0 {
                        continue;
                    }
                    let ni = i as i64 + di;
                    let nj = j as i64 + dj;
                    let wrapi = |k: i64, periodic: bool| -> Option<usize> {
                        let n = GRID_POINTS as i64;
                        if (0..n).contains(&k) {
                            Some(k as usize)
                        } else if periodic {
                            // The first and last grid lines coincide.
                            Some(k.rem_euclid(n - 1) as usize)
                        } else {
                            None
                        }
                    };
                    let (Some(ni), Some(nj)) =
                        (wrapi(ni, sec.pu.is_some()), wrapi(nj, sec.pv.is_some()))
                    else {
                        is_max = false;
                        is_min = false;
                        continue;
                    };
                    let f1 = g(ni, nj);
                    is_max &= f0 >= f1;
                    is_min &= f0 <= f1;
                }
            }
            if !(is_max || is_min) {
                continue;
            }
            if let Some(s) = extremum_seed(&sec, Point2::new(ui, vj)) {
                seeds.push(s);
            }
        }
    }

    let mut curves = Vec::new();
    let mut traced: Vec<Vec<SectionPoint>> = Vec::new();
    for seed in seeds {
        if traced.iter().any(|c| covers(c, seed.p)) {
            continue;
        }
        let (fwd, end) = march(&sec, seed, 1.0, scale, true)?;
        let (pts, closed) = match end {
            MarchEnd::Closed => (fwd, true),
            MarchEnd::Boundary => {
                let (mut back, _) = march(&sec, seed, -1.0, scale, false)?;
                back.reverse();
                back.pop();
                back.extend(fwd);
                (back, false)
            }
        };
        if pts.len() < 2 {
            continue;
        }
        curves.push(fit(&sec, pts.clone(), closed)?);
        traced.push(pts);
    }
    Ok(curves)
}

/// True when `p` lies on the polyline through the traced points (within a small fraction of
/// the local chord: the bulge of the section over a chord turning by up to 0.4 rad).
fn covers(pts: &[SectionPoint], p: Point3) -> bool {
    let n = pts.len();
    (0..n).any(|i| {
        let a = pts[i].p;
        let b = pts[(i + 1) % n].p;
        let ab = b - a;
        let len2 = ab.length_squared();
        let t = if len2 > 0.0 {
            ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (a + ab * t).distance_to(p) <= 0.05 * len2.sqrt() + 1e-9
    })
}

/// A section point beside the extremum of `F` near the grid node `uv0`, or `None` when the
/// extremum is a point contact or no zero of the quadratic model lies beside it.
fn extremum_seed<E: SurfaceEvaluator>(sec: &Section<'_, E>, uv0: Point2) -> Option<SectionPoint> {
    let n = sec.normal;
    let mut uv = uv0;
    let mut d = sec.eval(uv, 2)?;
    for _ in 0..30 {
        let (fu, fv) = (n.dot(d.du), n.dot(d.dv));
        let (a, b, c) = (n.dot(d.duu), n.dot(d.duv), n.dot(d.dvv));
        let det = a * c - b * b;
        if det.is_nan() || det == 0.0 {
            return None;
        }
        let su = -(c * fu - b * fv) / det;
        let sv = -(a * fv - b * fu) / det;
        uv = Point2::new(uv.x + su, uv.y + sv);
        if !sec.inside(uv) {
            return None;
        }
        d = sec.eval(uv, 2)?;
        if su.hypot(sv) <= 1e-15 * (1.0 + uv.x.hypot(uv.y)) {
            break;
        }
    }
    let f = n.dot(d.point - sec.origin);
    if f.abs() <= ON_PLANE {
        return None;
    }
    let (a, b, c) = (n.dot(d.duu), n.dot(d.duv), n.dot(d.dvv));
    // Eigenvalues and eigenvectors of the Hessian [[a, b], [b, c]].
    let mean = 0.5 * (a + c);
    let rad = (0.25 * (a - c) * (a - c) + b * b).sqrt();
    for lambda in [mean + rad, mean - rad] {
        if (lambda * f).is_nan() || lambda * f >= 0.0 {
            continue;
        }
        let e = if b.abs() > 0.0 {
            Point2::new(lambda - c, b)
        } else if (lambda - a).abs() <= (lambda - c).abs() {
            Point2::new(1.0, 0.0)
        } else {
            Point2::new(0.0, 1.0)
        };
        let len = e.x.hypot(e.y);
        let t = (-2.0 * f / lambda).sqrt() / len;
        let guess = Point2::new(uv.x + e.x * t, uv.y + e.y * t);
        if !sec.inside(guess) {
            continue;
        }
        let target = sec.eval(guess, 0)?.point;
        if let Some(s) = sec.project(target, guess) {
            return Some(s);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::Torus;
    use std::f64::consts::{FRAC_1_SQRT_2, PI};

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn torus() -> Torus {
        Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap()
    }

    #[test]
    fn closed_loops_start_at_their_seeds_with_chord_length_knots() {
        let t = torus();
        let n = Vector3::new(0.0, 1.0, 1.0).normalized();
        let seeds = [Point2::new(0.0, 0.0), Point2::new(0.0, PI)];
        let curves = trace_section(&t, Point3::ORIGIN, n, &seeds).unwrap();
        assert_eq!(curves.len(), 2);
        let starts = [p(-4.0, 0.0, 0.0), p(4.0, 0.0, 0.0)];
        let heads = [
            Vector3::new(0.0, -FRAC_1_SQRT_2, FRAC_1_SQRT_2),
            Vector3::new(0.0, FRAC_1_SQRT_2, -FRAC_1_SQRT_2),
        ];
        for (c, (s, h)) in curves.iter().zip(starts.iter().zip(heads)) {
            let r = c.parameter_range();
            assert_eq!(r.start, 0.0);
            assert!(c.point_at(r.start).unwrap().distance_to(*s) < 1e-12);
            assert!(c.point_at(r.end).unwrap().distance_to(*s) < 1e-12);
            let d = c.tangent(r.start).unwrap();
            assert!((d - h).length() < 1e-9, "{d:?}");
            for i in 0..=200 {
                let q = c
                    .point_at(r.start + (r.end - r.start) * f64::from(i) / 200.0)
                    .unwrap();
                assert!(t.distance_to(q) <= 1e-3);
                assert!(n.dot(q - Point3::ORIGIN).abs() <= 1e-3);
            }
        }
    }

    #[test]
    fn a_loop_smaller_than_a_grid_cell_is_found() {
        // The plane n·x = reach − 5e-7 is just inside the torus's support point along n,
        // so it cuts off one closed loop of about 1e-3 cm around that point.
        let t = torus();
        let n = Vector3::new(0.0, 1.0, 1.0).normalized();
        let reach = 3.0 * FRAC_1_SQRT_2 + 1.0;
        let o = Point3::ORIGIN + n * (reach - 5e-7);
        let curves = trace_section(&t, o, n, &[]).unwrap();
        assert_eq!(curves.len(), 1);
        let c = &curves[0];
        let r = c.parameter_range();
        assert!(
            c.point_at(r.start)
                .unwrap()
                .distance_to(c.point_at(r.end).unwrap())
                < 1e-12
        );
        let support = p(0.0, 3.0, 0.0) + n;
        for i in 0..=100 {
            let q = c
                .point_at(r.start + (r.end - r.start) * f64::from(i) / 100.0)
                .unwrap();
            assert!(t.distance_to(q) <= 1e-6, "{}", t.distance_to(q));
            assert!(n.dot(q - o).abs() <= 1e-6);
            assert!(q.distance_to(support) < 1e-2);
        }
    }
}
