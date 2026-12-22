//! Closest-point parameters on a NURBS surface.
//!
//! The surface is split into its knot-span patches, visited in the order of the distance
//! from the point to their control-point boxes until no remaining box can hold a closer
//! point. Inside a patch, in local coordinates `(s, t) ∈ [0, 1]²`, the search starts from the
//! best projection onto the iso curves at `s = i / (2·degree_u)` and `t = j / (2·degree_v)`,
//! runs a box-constrained Newton iteration on the squared distance and falls back to
//! alternating iso-curve projections.

use cw_math::Point2;

use crate::surface::{NurbsSurface, surface_point_index};

/// Convergence tolerance of the patch Newton iteration, in local coordinates.
const NEWTON_TOLERANCE: f64 = 1e-6;

/// Iterations of the patch Newton iteration.
const NEWTON_MAX_ITERATIONS: usize = 50;

/// Rounds of alternating iso-curve projections after a failed Newton iteration.
const ALTERNATING_ROUNDS: usize = 10;

/// Squared movement below which the alternating projections stop.
const ALTERNATING_STOP: f64 = 2.5e-13;

/// Samples of the iso-curve projection per unit of local parameter and degree.
const CURVE_SAMPLES_PER_DEGREE: usize = 8;

/// One knot-span patch.
struct Patch {
    bound: f64,
    u: (f64, f64),
    v: (f64, f64),
}

fn d2(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])
}

/// Evaluation inside one patch in local coordinates.
struct Local<'a> {
    s: &'a NurbsSurface,
    p: &'a Patch,
}

impl Local<'_> {
    fn uv(&self, s: f64, t: f64) -> (f64, f64) {
        (
            self.p.u.0 + (self.p.u.1 - self.p.u.0) * s,
            self.p.v.0 + (self.p.v.1 - self.p.v.0) * t,
        )
    }

    /// Point and local first and second derivatives.
    fn ders(&self, s: f64, t: f64) -> [[[f64; 3]; 4]; 4] {
        let (u, v) = self.uv(s, t);
        let mut d = self.s.eval_uv(u, v, 2);
        let (hu, hv) = (self.p.u.1 - self.p.u.0, self.p.v.1 - self.p.v.0);
        for (k, row) in d.iter_mut().enumerate() {
            for (l, c) in row.iter_mut().enumerate() {
                let f = hu.powi(k as i32) * hv.powi(l as i32);
                for x in c.iter_mut() {
                    *x *= f;
                }
            }
        }
        d
    }

    fn point(&self, s: f64, t: f64) -> [f64; 3] {
        let (u, v) = self.uv(s, t);
        self.s.eval_uv(u, v, 0)[0][0]
    }

    /// Closest parameter on the iso curve with the other local coordinate held at `fixed`
    /// (`along_t` true: the curve runs along `t`). Returns `(distance², parameter)`.
    fn project_iso(&self, q: [f64; 3], fixed: f64, along_t: bool) -> (f64, f64) {
        let deg = if along_t {
            self.s.degree_v()
        } else {
            self.s.degree_u()
        };
        let n = CURVE_SAMPLES_PER_DEGREE * deg.max(1);
        let at = |x: f64| {
            if along_t {
                self.point(fixed, x)
            } else {
                self.point(x, fixed)
            }
        };
        let mut best = (f64::INFINITY, 0.0);
        for i in 0..=n {
            let x = i as f64 / n as f64;
            let dd = d2(at(x), q);
            if dd < best.0 {
                best = (dd, x);
            }
        }
        let mut x = best.1;
        for _ in 0..NEWTON_MAX_ITERATIONS {
            let d = if along_t {
                self.ders(fixed, x)
            } else {
                self.ders(x, fixed)
            };
            let (c, c1, c2) = if along_t {
                (d[0][0], d[0][1], d[0][2])
            } else {
                (d[0][0], d[1][0], d[2][0])
            };
            let r = [c[0] - q[0], c[1] - q[1], c[2] - q[2]];
            let g = r[0] * c1[0] + r[1] * c1[1] + r[2] * c1[2];
            let h = c1[0] * c1[0]
                + c1[1] * c1[1]
                + c1[2] * c1[2]
                + r[0] * c2[0]
                + r[1] * c2[1]
                + r[2] * c2[2];
            if !(h > 0.0) {
                break;
            }
            let next = (x - g / h).clamp(0.0, 1.0);
            let dn = d2(at(next), q);
            if !(dn <= best.0) {
                break;
            }
            let step = (next - x).abs();
            x = next;
            best = (dn, x);
            if step < NEWTON_TOLERANCE * 1e-6 {
                break;
            }
        }
        best
    }

    /// Box-constrained Newton iteration on the squared distance from `(s, t)`; `None` when it
    /// does not converge.
    fn newton(&self, q: [f64; 3], mut s: f64, mut t: f64) -> Option<(f64, f64)> {
        for _ in 0..NEWTON_MAX_ITERATIONS {
            let d = self.ders(s, t);
            let (c, su, sv, suu, suv, svv) = (d[0][0], d[1][0], d[0][1], d[2][0], d[1][1], d[0][2]);
            let r = [c[0] - q[0], c[1] - q[1], c[2] - q[2]];
            let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            let gu = dot(r, su);
            let gv = dot(r, sv);
            let huu = dot(su, su) + dot(r, suu);
            let huv = dot(su, sv) + dot(r, suv);
            let hvv = dot(sv, sv) + dot(r, svv);
            let det = huu * hvv - huv * huv;
            if !(det.abs() > 0.0) || !det.is_finite() {
                return None;
            }
            let ds = -(hvv * gu - huv * gv) / det;
            let dt = -(huu * gv - huv * gu) / det;
            let ns = (s + ds).clamp(0.0, 1.0);
            let nt = (t + dt).clamp(0.0, 1.0);
            let moved = (ns - s).abs().max((nt - t).abs());
            s = ns;
            t = nt;
            if moved < NEWTON_TOLERANCE {
                return Some((s, t));
            }
        }
        None
    }

    /// The closest local parameters in this patch and their squared distance.
    fn solve(&self, q: [f64; 3]) -> (f64, f64, f64) {
        let (du, dv) = (self.s.degree_u().max(1), self.s.degree_v().max(1));
        let mut start = (f64::INFINITY, 0.0, 0.0);
        for i in 0..=2 * du {
            let s = if i == 2 * du {
                1.0
            } else {
                i as f64 / (2 * du) as f64
            };
            let (dd, t) = self.project_iso(q, s, true);
            if dd < start.0 {
                start = (dd, s, t);
            }
        }
        for j in 0..=2 * dv {
            let t = if j == 2 * dv {
                1.0
            } else {
                j as f64 / (2 * dv) as f64
            };
            let (dd, s) = self.project_iso(q, t, false);
            if dd < start.0 {
                start = (dd, s, t);
            }
        }
        let (mut s, mut t) = (start.1, start.2);
        if let Some((ns, nt)) = self.newton(q, s, t) {
            let dd = d2(self.point(ns, nt), q);
            if dd <= start.0 {
                return (dd, ns, nt);
            }
            return start;
        }
        let mut prev = self.point(s, t);
        for _ in 0..ALTERNATING_ROUNDS {
            t = self.project_iso(q, s, true).1;
            s = self.project_iso(q, t, false).1;
            let p = self.point(s, t);
            let moved = d2(p, prev);
            prev = p;
            if moved <= ALTERNATING_STOP {
                break;
            }
        }
        let dd = d2(prev, q);
        if dd < start.0 { (dd, s, t) } else { start }
    }
}

/// The parameters of the surface point closest to `q` (see the module documentation), then
/// wrapped into a periodic direction's range.
pub(crate) fn project(s: &NurbsSurface, q: [f64; 3]) -> Point2 {
    if s.is_empty() {
        return Point2::new(0.0, 0.0);
    }
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (ku, kv) = (s.evaluation_knots_u(), s.evaluation_knots_v());
    let (cu, cv) = (s.control_point_count_u(), s.control_point_count_v());
    let pts = s.control_points();
    let mut patches = Vec::new();
    for i in pu..cu {
        if !(ku[i] < ku[i + 1]) {
            continue;
        }
        for j in pv..cv {
            if !(kv[j] < kv[j + 1]) {
                continue;
            }
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for a in i - pu..=i {
                for b in j - pv..=j {
                    let p = pts[surface_point_index(a, b, cv)];
                    for (k, x) in [p.x, p.y, p.z].into_iter().enumerate() {
                        lo[k] = lo[k].min(x);
                        hi[k] = hi[k].max(x);
                    }
                }
            }
            let mut bound = 0.0;
            for k in 0..3 {
                let d = (lo[k] - q[k]).max(q[k] - hi[k]).max(0.0);
                bound += d * d;
            }
            patches.push(Patch {
                bound,
                u: (ku[i], ku[i + 1]),
                v: (kv[j], kv[j + 1]),
            });
        }
    }
    patches.sort_by(|a, b| a.bound.total_cmp(&b.bound));
    let mut best: Option<(f64, f64, f64)> = None;
    for p in &patches {
        if let Some(b) = best
            && p.bound > b.0
        {
            break;
        }
        let local = Local { s, p };
        let (dd, ls, lt) = local.solve(q);
        if best.is_none_or(|b| dd < b.0) {
            let (u, v) = local.uv(ls, lt);
            best = Some((dd, u, v));
        }
    }
    let (_, seed_u, seed_v) = best.unwrap_or((0.0, s.u_range().start, s.v_range().start));
    let (mut u, mut v) = match refine(s, q, seed_u, seed_v, false) {
        Ok(uv) => uv,
        Err(_) => match refine(s, q, seed_u, seed_v, true) {
            Ok(uv) | Err(uv) => uv,
        },
    };
    for (t, r, period) in [
        (&mut u, s.u_range(), s.period_u()),
        (&mut v, s.v_range(), s.period_v()),
    ] {
        if let Some(period) = period.filter(|p| *p > 0.0) {
            while *t < r.start {
                *t += period;
            }
            while *t > r.end {
                *t -= period;
            }
        }
    }
    Point2::new(u, v)
}

/// Tolerance of the whole-surface refinement.
const REFINE_TOLERANCE: f64 = 1e-9;

/// Iterations of the whole-surface refinement.
const REFINE_MAX_ITERATIONS: usize = 50;

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        b[1] * a[0] - a[1] * b[0],
    ]
}

#[inline]
fn unit3(a: [f64; 3]) -> [f64; 3] {
    let l2 = (a[0] * a[0] + a[1] * a[1]) + a[2] * a[2];
    if l2 >= 1e-20 {
        let l = l2.sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}

#[inline]
fn add_scaled(a: [f64; 3], s: f64, b: [f64; 3]) -> [f64; 3] {
    [a[0] * s + b[0], a[1] * s + b[1], a[2] * s + b[2]]
}

/// Principal curvatures `(k1, k2)` and unit directions `(d1, d2)` of the refinement.
#[allow(clippy::many_single_char_names)]
fn principal(
    su: [f64; 3],
    sv: [f64; 3],
    suu: [f64; 3],
    suv: [f64; 3],
    svv: [f64; 3],
) -> (f64, f64, [f64; 3], [f64; 3]) {
    let zero = (0.0, 0.0, [0.0; 3], [0.0; 3]);
    let sq = |x: [f64; 3]| (x[0] * x[0] + x[1] * x[1]) + x[2] * x[2];
    let (e0, g0) = (sq(su), sq(sv));
    if e0 == 0.0 || g0 == 0.0 {
        return zero;
    }
    let s = (g0 * e0).sqrt();
    let e = e0 / s;
    let f = ((sv[0] * su[0] + sv[1] * su[1]) + sv[2] * su[2]) / s;
    let g = g0 / s;
    let nraw = cross3(su, sv);
    if nraw.iter().all(|c| c.abs() <= 1e-11) && sq(nraw) <= 1e-22 {
        return zero;
    }
    let n = unit3(nraw);
    let form = |x: [f64; 3]| ((n[1] * x[1] + n[0] * x[0]) + n[2] * x[2]) / s;
    let (l, m, nn) = (form(suu), form(suv), form(svv));
    let mut a = nn * f - m * g;
    let mut b = nn * e - l * g;
    let mut c = m * e - l * f;
    let small = (nn * f).abs() * 1e-11;
    for x in [&mut a, &mut b, &mut c] {
        if x.abs() < small {
            *x = 0.0;
        }
    }
    let rel = |x: &mut f64, y: f64| {
        if y != 0.0 && (*x / y).abs() < 1e-20 {
            *x = 0.0;
        }
    };
    rel(&mut a, b);
    rel(&mut b, a);
    rel(&mut c, b);
    rel(&mut b, c);
    rel(&mut c, a);
    rel(&mut a, c);
    if let Some(d) = [a, b, c].into_iter().find(|x| *x != 0.0) {
        a /= d;
        b /= d;
        c /= d;
    }
    for x in [&mut a, &mut b, &mut c] {
        if x.abs() < 1e-10 {
            *x = 0.0;
        }
    }
    let disc = b * b - (a * 4.0) * c;
    let sqd = disc.abs().sqrt();
    let dir = |x: f64, y: f64| {
        unit3([
            x * su[0] + y * sv[0],
            x * su[1] + y * sv[1],
            x * su[2] + y * sv[2],
        ])
    };
    let curv = |x: f64, y: f64| {
        let xy2 = y * x + y * x;
        let num = (xy2 * m + x * x * l) + y * y * nn;
        let den = (xy2 * f + x * x * e) + y * y * g;
        if den == 0.0 {
            if num >= 0.0 {
                f64::NEG_INFINITY
            } else {
                f64::INFINITY
            }
        } else {
            -num / den
        }
    };
    let (k1, k2, mut d1, mut d2);
    if sqd < 1e-10 || disc == 0.0 {
        d1 = unit3(su);
        k1 = -l / e;
        k2 = k1;
        d2 = unit3(cross3(n, d1));
    } else if disc < 0.0 {
        return zero;
    } else {
        let (p, q) = (b - sqd, sqd + b);
        let ((x1, y1), (mut x2, mut y2)) = if q.abs() < p.abs() {
            ((p, -2.0 * c), (-2.0 * a, p))
        } else {
            ((-2.0 * a, q), (q, -2.0 * c))
        };
        if y2 * x1 - x2 * y1 < 0.0 {
            x2 = -x2;
            y2 = -y2;
        }
        d1 = dir(x1, y1);
        d2 = dir(x2, y2);
        k1 = curv(x1, y1);
        k2 = curv(x2, y2);
    }
    let is_zero = |d: [f64; 3]| sq(d) <= 1e-12;
    if is_zero(d1) {
        d1 = unit3(cross3(d2, n));
    } else if is_zero(d2) {
        d2 = unit3(cross3(n, d1));
    }
    (k1, k2, d1, d2)
}

/// The whole-surface refinement of a seed `(u, v)` towards the foot of `q`.
///
/// Each iteration evaluates the point and its first and second derivatives. It succeeds
/// after four consecutive evaluations within `1e-9` of `q`, or when the distance from `q`
/// to the normal line, `|n × (q − S)|`, is below `1e-9`. Otherwise a curvature-corrected
/// step along the principal directions is taken (in safe mode the distance `|q − S|` is
/// tracked and the curvature factors keep their safe signs), halving back towards the
/// previous parameters when the tracked distance grows. A non-periodic direction is
/// clamped into its range; when one parameter is stuck at a bound the other moves by a
/// one-dimensional Newton step along that edge. `Err` carries the last parameters after 50
/// iterations or a stalled backtrack.
#[allow(clippy::too_many_lines, clippy::many_single_char_names)]
fn refine(
    s: &NurbsSurface,
    q: [f64; 3],
    seed_u: f64,
    seed_v: f64,
    safe: bool,
) -> Result<(f64, f64), (f64, f64)> {
    let tol = REFINE_TOLERANCE;
    let (ru, rv) = (s.u_range(), s.v_range());
    let (bound_u, bound_v) = (s.period_u().is_none(), s.period_v().is_none());
    let clamp = |t: f64, lo: f64, hi: f64, bounded: bool| {
        if !bounded {
            t
        } else if t < lo {
            lo
        } else if t > hi {
            hi
        } else {
            t
        }
    };
    let mut u = clamp(seed_u, ru.start, ru.end, bound_u);
    let mut v = clamp(seed_v, rv.start, rv.end, bound_v);
    let (mut coincide, mut stall, mut iteration) = (0, 3, 0);
    let mut boundary = false;
    let mut last_clamped = false;
    let mut prev_h: Option<f64> = None;
    let (mut u_prev, mut v_prev) = (u, v);
    loop {
        let d = s.eval_uv(u, v, 2);
        let (p, su, sv, suu, suv, svv) = (d[0][0], d[1][0], d[0][1], d[2][0], d[1][1], d[0][2]);
        let dx = p[0] - q[0];
        let dy = p[1] - q[1];
        let dz = p[2] - q[2];
        if dx.abs() <= tol
            && dy.abs() <= tol
            && dz.abs() <= tol
            && (dy * dy + dx * dx) + dz * dz <= tol * tol
        {
            if coincide < 3 {
                coincide += 1;
            } else {
                return Ok((u, v));
            }
        } else {
            coincide = 0;
        }
        let r = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
        let n = unit3(cross3(su, sv));
        let (mut k1, mut k2, d1, d2) = principal(su, sv, suu, suv, svv);
        if k1.is_infinite() {
            k1 = 0.0;
        }
        if k2.is_infinite() {
            k2 = 0.0;
        }
        let nr = cross3(n, r);
        let mut h = dot3(nr, nr).sqrt();
        if h < tol {
            return Ok((u, v));
        }
        'step: {
            if !boundary {
                if safe {
                    h = dot3(r, r).sqrt();
                }
                let take = iteration < 1 || prev_h.is_none_or(|ph| h <= ph);
                let take = take || {
                    let ph = prev_h.unwrap_or(h);
                    if last_clamped && h - ph < 1e-11 {
                        stall -= 1;
                        stall > 0
                    } else {
                        false
                    }
                };
                if !take {
                    let (du, dv) = (u - u_prev, v - v_prev);
                    let mv = [
                        su[0] * du + sv[0] * dv,
                        su[1] * du + sv[1] * dv,
                        su[2] * du + sv[2] * dv,
                    ];
                    if dot3(mv, mv).sqrt() < tol {
                        return Err((u, v));
                    }
                    u = du * 0.5 + u_prev;
                    v = dv * 0.5 + v_prev;
                    break 'step;
                }
            }
            prev_h = Some(h);
            u_prev = u;
            v_prev = v;
            let am = add_scaled(r, k1, n);
            let bm = add_scaled(r, k2, n);
            let mut f1 = ((am[0] * d1[2] - am[2] * d1[0]) * d2[1]
                + (am[2] * d1[1] - am[1] * d1[2]) * d2[0])
                + (am[1] * d1[0] - am[0] * d1[1]) * d2[2];
            let mut f2 = ((bm[2] * d2[1] - bm[1] * d2[2]) * d1[0]
                + (bm[0] * d2[2] - bm[2] * d2[0]) * d1[1])
                + (bm[1] * d2[0] - bm[0] * d2[1]) * d1[2];
            let limit = |f: f64| if f >= 0.0 { f.max(0.1) } else { f.min(-0.1) };
            f1 = limit(f1);
            f2 = limit(f2);
            if safe {
                if f1 > 0.0 {
                    f1 = -1.0;
                }
                if f2 < 0.0 {
                    f2 = 1.0;
                }
            }
            let w = [
                r[1] * n[2] - r[2] * n[1],
                r[2] * n[0] - r[0] * n[2],
                r[0] * n[1] - r[1] * n[0],
            ];
            let a1 = ((d2[1] * w[1] + d2[0] * w[0]) + d2[2] * w[2]) / f1;
            let a2 = ((d1[1] * w[1] + d1[0] * w[0]) + d1[2] * w[2]) / f2;
            let dd = [
                a1 * d1[0] + a2 * d2[0],
                a1 * d1[1] + a2 * d2[1],
                a1 * d1[2] + a2 * d2[2],
            ];
            let a = dot3(su, dd);
            let b = dot3(sv, dd);
            let e = dot3(su, su);
            let f = dot3(sv, su);
            let g = dot3(sv, sv);
            let det = g * e - f * f;
            let z = 1e-20;
            let (mut du, mut dv) = if det != 0.0 {
                ((g * a - f * b) / det, (e * b - f * a) / det)
            } else {
                (0.0, 0.0)
            };
            let u_ok = g * z * 100.0 <= e;
            let v_ok = e * z * 100.0 <= g;
            if u_ok && !v_ok {
                du = a / e;
                dv = 0.0;
            } else if !u_ok && v_ok {
                du = 0.0;
                dv = b / g;
            }
            let mut un = du + u;
            let mut vn = dv + v;
            let ed = unit3(dd);
            let sdist = (r[1] * ed[1] + r[0] * ed[0]) + r[2] * ed[2];
            last_clamped = false;
            let mut u_stuck = false;
            let mut v_stuck = false;
            if bound_u {
                if un < ru.start {
                    un = ru.start;
                    u_stuck = u == ru.start;
                    last_clamped = true;
                } else if un > ru.end {
                    un = ru.end;
                    u_stuck = u == ru.end;
                    last_clamped = true;
                }
            }
            if bound_v {
                if vn < rv.start {
                    vn = rv.start;
                    v_stuck = v == rv.start;
                    last_clamped = true;
                } else if vn > rv.end {
                    vn = rv.end;
                    v_stuck = v == rv.end;
                    last_clamped = true;
                }
            }
            match (u_stuck, v_stuck) {
                (false, false) => {
                    u = un;
                    v = vn;
                }
                (true, true) => return Ok((u, v)),
                (true, false) => {
                    let g = (sv[0] * sv[0] + sv[1] * sv[1]) + sv[2] * sv[2];
                    let qv = [
                        svv[2] * sv[1] - svv[1] * sv[2],
                        svv[0] * sv[2] - svv[2] * sv[0],
                        svv[1] * sv[0] - svv[0] * sv[1],
                    ];
                    let kv = edge_factor(sv, qv, g, r, safe);
                    let mut vn = ((sv[1] * r[1] + sv[0] * r[0]) + sv[2] * r[2]) / (kv * g) + v;
                    if bound_v && (vn < rv.start || vn > rv.end) {
                        let at = if vn < rv.start { rv.start } else { rv.end };
                        if v == at {
                            return Ok((u, v));
                        }
                        vn = at;
                    }
                    if sdist.abs() >= tol {
                        u = un;
                        v = vn;
                        boundary = true;
                    } else {
                        return Ok((u, v));
                    }
                }
                (false, true) => {
                    let e = (su[0] * su[0] + su[1] * su[1]) + su[2] * su[2];
                    let qu = [
                        suu[2] * su[1] - suu[1] * su[2],
                        suu[0] * su[2] - suu[2] * su[0],
                        suu[1] * su[0] - suu[0] * su[1],
                    ];
                    let ku = edge_factor(su, qu, e, r, safe);
                    let mut un = ((su[0] * r[0] + su[1] * r[1]) + su[2] * r[2]) / (ku * e) + u;
                    if bound_u && (un < ru.start || un > ru.end) {
                        let at = if un < ru.start { ru.start } else { ru.end };
                        if u == at {
                            return Ok((u, v));
                        }
                        un = at;
                    }
                    if sdist.abs() >= tol {
                        u = un;
                        v = vn;
                        boundary = true;
                    } else {
                        return Ok((u, v));
                    }
                }
            }
        }
        iteration += 1;
        if iteration >= REFINE_MAX_ITERATIONS {
            return Err((u, v));
        }
    }
}

/// The curvature factor `1 − ((t × q) / G²)·r` of a one-dimensional step along an edge with
/// tangent `t`, `q = t × t′`, kept away from zero (at least `0.1` in magnitude) and, in safe
/// mode, positive.
fn edge_factor(t: [f64; 3], q: [f64; 3], g: f64, r: [f64; 3], safe: bool) -> f64 {
    let g2 = g * g;
    let mut k = 1.0
        - ((((t[2] * q[1] - t[1] * q[2]) / g2) * r[0] + ((t[0] * q[2] - t[2] * q[0]) / g2) * r[1])
            + ((t[1] * q[0] - t[0] * q[1]) / g2) * r[2]);
    if safe && k < 0.0 {
        k = 1.0;
    }
    if k.abs() <= 0.1 {
        k = if k >= 0.0 { 0.1 } else { -0.1 };
    }
    k
}
