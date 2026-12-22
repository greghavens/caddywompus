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
    let (_, mut u, mut v) = best.unwrap_or((0.0, s.u_range().start, s.v_range().start));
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
