//! The kernel's general edge subdivision, for curves that are neither straight nor
//! circular: ellipses away from round, splines and polylines.
//!
//! A span is halved recursively. Down to a threshold depth every span is split; below it
//! a span is kept once its chord follows the curve: the curve at the midpoint and at two
//! further fractions stays within the surface tolerance of the chord, the tangents at
//! both ends and the directions to the sampled points stay within the normal tolerance of
//! the chord, and the chord stays within the maximum edge length. A span's midpoint snaps
//! to the nearest discontinuity of the curve inside it.
//!
//! At the deepest level a spline is walked instead: equal chord steps of its length over
//! the grid lines are taken from both ends inward, each grown while its chord passes the
//! same test, until the two walks meet.

use super::discontinuity::{discontinuities, is_spline};
use super::edge::{EdgeFacetSettings, evaluate_curve};
use cw_geom::Curve3D;
use cw_math::Point3;
use cw_math::eval::{CurveEvaluator, EvalError};

/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;
/// The kernel's normal (angle) tolerance.
const RESNOR: f64 = 1e-10;

type V = [f64; 3];

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn len_sq(a: V) -> f64 {
    a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
}

fn unit(a: V) -> V {
    let l = len_sq(a).sqrt();
    if l > 0.0 {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}

/// Whether two points lie within `d` of each other.
fn within(a: V, b: V, d: f64) -> bool {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    if dx <= d && -d <= dx && dy <= d && -d <= dy && dz <= d && -d <= dz {
        return dy * dy + dx * dx + dz * dz <= d * d;
    }
    false
}

/// A point on the curve with its parameter, unit tangent and speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The model point.
    pub point: V,
    /// Its curve parameter.
    pub t: f64,
    /// The unit tangent (zero where the curve stops).
    pub tangent: V,
    /// The length of the first derivative.
    pub speed: f64,
}

impl Sample {
    /// The model point.
    #[must_use]
    pub fn point3(&self) -> Point3 {
        Point3::new(self.point[0], self.point[1], self.point[2])
    }
}

/// The curve's point, tangent and speed at `t`.
///
/// # Errors
/// An evaluation failure.
pub fn sample(curve: &Curve3D, t: f64) -> Result<Sample, EvalError> {
    let d = evaluate_curve(curve, t, 1)?;
    let v = [d.d1.x, d.d1.y, d.d1.z];
    Ok(Sample {
        point: [d.point.x, d.point.y, d.point.z],
        t,
        tangent: unit(v),
        speed: len_sq(v).sqrt(),
    })
}

fn position(curve: &Curve3D, t: f64) -> Result<Sample, EvalError> {
    let p = evaluate_curve(curve, t, 0)?.point;
    Ok(Sample {
        point: [p.x, p.y, p.z],
        t,
        tangent: [0.0; 3],
        speed: 0.0,
    })
}

/// What the edge's faces add to its subdivision.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeContext {
    /// The co-edges on the edge: one on a sheet's open edge, two on a manifold edge.
    pub coedge_count: usize,
    /// Parameters the faces force onto the edge (other vertices lying on it, and their
    /// grids' lines), in order along the edge.
    pub forced: Vec<f64>,
    /// Whether a face's refinement contributed parameters (this drops the depth
    /// reduction).
    pub face_parameters: bool,
    /// The curve's discontinuities as its stored body records them, in place of those
    /// found from the curve: an intersection curve keeps its own, which the spline
    /// standing for it need not show.
    pub discontinuities: Option<Vec<super::discontinuity::Discontinuity>>,
}

impl EdgeContext {
    /// An edge between two faces with nothing forced onto it.
    #[must_use]
    pub fn manifold() -> Self {
        Self {
            coedge_count: 2,
            forced: Vec::new(),
            face_parameters: false,
            discontinuities: None,
        }
    }
}

/// The tolerances one subdivision runs with.
#[derive(Clone, Copy, Debug)]
struct Limits {
    /// The squared surface tolerance.
    dev2: f64,
    /// The cosine of the normal tolerance; 0 when unset.
    cos_n: f64,
    /// The maximum edge length and its square.
    max_len: f64,
    max_len2: f64,
    /// The grid lines the spline length is divided over.
    grid: f64,
}

struct Subdivider<'a> {
    curve: &'a Curve3D,
    rev: bool,
    lim: Limits,
    spline: bool,
    span: f64,
    t0: f64,
    t1: f64,
    length: Option<f64>,
    breaks: Vec<f64>,
    tangent_breaks: bool,
    inited: bool,
    use_chord: bool,
    chord: f64,
    step: f64,
    min_frac: f64,
    threshold: i32,
}

impl Subdivider<'_> {
    fn after(&self, x: f64, y: f64) -> bool {
        if self.rev { x < y } else { x > y }
    }

    fn before(&self, x: f64, y: f64) -> bool {
        if self.rev { x > y } else { x < y }
    }

    fn before_eq(&self, x: f64, y: f64) -> bool {
        if self.rev { y <= x } else { x <= y }
    }

    /// The kernel's chord test of the span `p0`–`p1` with the curve sampled at `m` (the
    /// fraction `f` along it) and at the fractions `a` and `b`: true when the span must be
    /// split.
    fn must_split(
        &self,
        p0: &Sample,
        p1: &Sample,
        m: V,
        f: f64,
        a: f64,
        b: f64,
    ) -> Result<bool, EvalError> {
        let dir = |q: V| {
            if self.rev {
                sub(p0.point, q)
            } else {
                sub(q, p0.point)
            }
        };
        let lerp = |g: f64, i: usize| g * p1.point[i] + (1.0 - g) * p0.point[i];
        let dev_at = |q: V, g: f64| {
            let d = [q[0] - lerp(g, 0), q[1] - lerp(g, 1), q[2] - lerp(g, 2)];
            len_sq(d)
        };
        let ch = dir(p1.point);
        let chsq = len_sq(ch);
        let chu = unit(ch);
        let mu = unit(dir(m));
        let mut dev = dev_at(m, f);
        let dot_t = dot(p1.tangent, p0.tangent);
        let c_ch0 = dot(chu, p0.tangent);
        let cm = dot(mu, p0.tangent);
        let q1 = position(self.curve, (p1.t - p0.t) * a + p0.t)?.point;
        let c1 = dot(unit(dir(q1)), p0.tangent);
        dev = dev.max(dev_at(q1, a));
        let cmin = if cm <= c1 { cm } else { c1 };
        let q2 = position(self.curve, (p1.t - p0.t) * b + p0.t)?.point;
        let c2 = dot(unit(dir(q2)), p0.tangent);
        dev = dev.max(dev_at(q2, b));
        let cmin = if cmin <= c2 { cmin } else { c2 };
        let l = &self.lim;
        let ok = (l.dev2 <= 0.0 || dev <= l.dev2)
            && 0.0 <= dot_t
            && (l.cos_n <= 0.0
                || (l.cos_n <= dot_t
                    && l.cos_n <= c_ch0
                    && l.cos_n <= dot(chu, p1.tangent)
                    && l.cos_n <= cmin))
            && dev < chsq
            && (l.max_len2 <= 0.0 || chsq <= l.max_len2);
        Ok(!ok)
    }

    /// The span's midpoint (snapped to the nearest discontinuity inside it) and its
    /// fraction along the span.
    fn midpoint(&self, p0: &Sample, p1: &Sample) -> Result<(Sample, f64), EvalError> {
        let tm = (p1.t - p0.t) * 0.5 + p0.t;
        if !self.breaks.is_empty() {
            let (lo, hi) = if self.rev { (p1.t, p0.t) } else { (p0.t, p1.t) };
            let b = &self.breaks;
            let i = b.partition_point(|&k| k < tm);
            let k = if i == b.len() {
                b[b.len() - 1]
            } else if i == 0 {
                b[0]
            } else if (b[i] - tm).abs() <= (b[i - 1] - tm).abs() {
                b[i]
            } else {
                b[i - 1]
            };
            if lo + RESNOR <= k && k <= hi - RESNOR {
                let pt = sample(self.curve, k)?;
                return Ok((pt, (k - p0.t) / (p1.t - p0.t)));
            }
        }
        Ok((sample(self.curve, tm)?, 0.5))
    }

    fn edge_length(&mut self) -> Result<f64, EvalError> {
        if let Some(l) = self.length {
            return Ok(l);
        }
        let (a, b) = if self.t0 <= self.t1 {
            (self.t0, self.t1)
        } else {
            (self.t1, self.t0)
        };
        let l = self.curve.length_between(a, b)?;
        self.length = Some(l);
        Ok(l)
    }

    /// One step of the length `self.step` from `from` toward `to`, and whether it stopped
    /// short of `to`.
    fn step_toward(&self, from: &Sample, to: &Sample) -> Result<(Sample, bool), EvalError> {
        let out = if within(from.point, to.point, RESABS) || (from.t - to.t).abs() < RESABS {
            *to
        } else {
            let l = self.step;
            let clamp = |s: f64| {
                let s = s.abs();
                if s < 1e-11 {
                    1e-11
                } else if 1.0 < s * 1e-11 {
                    1e11
                } else {
                    s
                }
            };
            let sf = clamp(from.speed);
            let st = clamp(to.speed);
            let (ft, tt) = (from.t, to.t);
            let mut t = tt;
            if tt <= ft {
                if tt < ft {
                    let ta = l / st + tt;
                    let tb = ft - l / sf;
                    if ta <= tb {
                        let mut big = tt - ta;
                        if (tt - ta).abs() <= (tb - ft).abs() {
                            big = tb - ft;
                        }
                        t = tb;
                        if tb < big.abs() + ta {
                            t = ta;
                        }
                    }
                }
            } else {
                let ta = l / sf + ft;
                let tb = tt - l / st;
                if ta <= tb {
                    let mut big = tt - tb;
                    if (tt - tb).abs() <= (ta - ft).abs() {
                        big = ta - ft;
                    }
                    t = tb;
                    if big.abs() + ta <= tb {
                        t = ta;
                    }
                }
            }
            sample(self.curve, t)?
        };
        let moved = RESABS < (out.t - to.t).abs() * out.speed;
        Ok((out, moved))
    }

    /// Whether the chord `a`–`b` may stand as one segment of the walk.
    fn acceptable(&self, a: &Sample, b: &Sample) -> Result<bool, EvalError> {
        let m = position(self.curve, (b.t - a.t) * 0.5 + a.t)?.point;
        if within(m, a.point, RESABS) && within(m, b.point, RESABS) {
            return Ok(true);
        }
        if within(a.point, b.point, self.chord) {
            return Ok(true);
        }
        if 0.0 < self.lim.max_len2 {
            let d = len_sq(sub(a.point, b.point));
            if self.lim.max_len2 < d {
                return Ok(false);
            }
        }
        Ok(!self.must_split(a, b, m, 0.5, 0.381, 0.619)?)
    }

    /// The walk from both ends of `p0`–`p1`; returns the points added.
    fn walk(&self, p0: &Sample, p1: &Sample, out: &mut Vec<Sample>) -> Result<i32, EvalError> {
        let (mut a, mut b) = (*p0, *p1);
        let mut front = Vec::new();
        let mut back = Vec::new();
        let mut count = 0;
        let near = |x: f64, y: f64| (x - y).abs() < 1e-11;
        loop {
            let (mut q0, ok0) = self.step_toward(&a, &b)?;
            if !ok0 {
                break;
            }
            let (mut q1, ok1) = self.step_toward(&b, &a)?;
            if !ok1 {
                break;
            }
            if near(q0.t, a.t) || near(q0.t, b.t) || near(q1.t, a.t) || near(q1.t, b.t) {
                break;
            }
            if !self.after(q0.t, a.t)
                || !self.after(b.t, q1.t)
                || !self.before_eq(q0.t, q1.t)
                || within(q0.point, q1.point, self.chord)
            {
                break;
            }
            let mut w = q0;
            while self.before(w.t, b.t) && self.acceptable(&a, &w)? {
                q0 = w;
                w = self.step_toward(&q0, &b)?.0;
            }
            if !self.before(q0.t, b.t) {
                break;
            }
            let mut w = q1;
            while self.after(w.t, a.t) && self.acceptable(&w, &b)? {
                q1 = w;
                w = self.step_toward(&q1, &a)?.0;
            }
            if !self.after(q1.t, a.t) {
                break;
            }
            if self.before_eq(q0.t, q1.t)
                && !within(q0.point, q1.point, self.chord)
                && RESNOR <= (q0.t - q1.t).abs()
            {
                front.push(q0);
                back.push(q1);
                count += 2;
                a = q0;
                b = q1;
                continue;
            }
            let mid = position(self.curve, (q1.t - q0.t) * 0.5 + q0.t)?;
            count += 1;
            front.push(mid);
            break;
        }
        out.extend(front);
        out.extend(back.into_iter().rev());
        Ok(count)
    }

    /// Subdivides `p0`–`p1`, `depth` levels above the deepest, pushing the interior
    /// points; returns the depth flags.
    fn subdivide(
        &mut self,
        p0: &Sample,
        p1: &Sample,
        depth: i32,
        mut levels: i32,
        out: &mut Vec<Sample>,
    ) -> Result<u32, EvalError> {
        let mut flags: u32 = 0;
        if depth == 0 {
            if !self.inited {
                self.inited = true;
                if self.spline {
                    let d = self.edge_length()?;
                    if RESABS < d.abs() {
                        let mut d = d.abs() / self.lim.grid;
                        for _ in 0..levels.max(0) {
                            d *= 0.5;
                        }
                        let floor = RESABS * 10.0;
                        let c = if floor <= d { d } else { floor };
                        if RESABS < c {
                            self.use_chord = true;
                            self.chord = c;
                            self.step = c;
                            if 0.0 < self.lim.max_len2 && self.lim.max_len < c {
                                self.step = self.lim.max_len;
                            }
                        }
                    }
                }
            }
            if self.use_chord {
                if within(p0.point, p1.point, self.chord * 0.5 + self.chord) {
                    return Ok(1);
                }
                let n = self.walk(p0, p1, out)?;
                let mut r = 1;
                if 0 < n && 0 < levels {
                    let l = (f64::from(n + 1).ln() / std::f64::consts::LN_2).ceil() as i32;
                    if l < levels {
                        levels = l;
                    }
                    r = 1u32 << (levels & 0x1f);
                }
                return Ok(r);
            }
            if self.tangent_breaks || levels < 1 {
                return Ok(1);
            }
            flags = 1;
        } else if depth < 0 {
            flags = 1u32 << ((-depth) & 0x1f);
            if levels < 1 {
                return Ok(flags);
            }
        }
        let (mid, f) = self.midpoint(p0, p1)?;
        if within(mid.point, p0.point, RESABS) && within(mid.point, p1.point, RESABS) {
            return Ok(flags);
        }
        if depth <= self.threshold {
            let a = f * 0.762;
            if !self.must_split(p0, p1, mid.point, f, a, a + 0.238)? {
                return Ok(flags);
            }
        }
        let lv = if 0 < depth { levels } else { levels - 1 };
        let ff = if 0.5 < f { 1.0 - f } else { f };
        let frac = ((p1.t - p0.t) / self.span).abs() * ff;
        if frac < self.min_frac {
            self.min_frac = frac;
        }
        let r1 = self.subdivide(p0, &mid, depth - 1, lv, out)?;
        out.push(mid);
        let r2 = self.subdivide(&mid, p1, depth - 1, lv, out)?;
        Ok(flags | r1 | r2)
    }
}

/// Whether the kernel treats the curve as periodic: every circle and ellipse, and a
/// periodic spline.
fn periodic(curve: &Curve3D) -> bool {
    match curve {
        Curve3D::Circle(_) | Curve3D::Arc(_) | Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_) => {
            true
        }
        Curve3D::Nurbs(n) => n.is_periodic(),
        _ => false,
    }
}

/// The interior points of the general subdivision of `curve` from `start` to `end` (the
/// samples at the edge's ends), and the depth flags it reports.
///
/// # Errors
/// An evaluation failure.
pub fn subdivide_edge(
    curve: &Curve3D,
    start: &Sample,
    end: &Sample,
    s: &EdgeFacetSettings,
    ctx: &EdgeContext,
) -> Result<(Vec<Sample>, u32), EvalError> {
    let grid_raw = f64::from(s.max_grid_lines);
    let (mut max_levels, min_raw) = if grid_raw == 0.0 {
        (9, 3)
    } else if grid_raw as i32 == 512 {
        (9, 2)
    } else {
        ((grid_raw.ln() / std::f64::consts::LN_2).ceil() as i32, 0)
    };
    if periodic(curve) {
        max_levels += 2;
    }
    let min_levels = min_raw + 3;
    let all = ctx
        .discontinuities
        .clone()
        .unwrap_or_else(|| discontinuities(curve));
    let spline = is_spline(curve);
    let mut reduction = if spline && !all.is_empty() { 2 } else { 0 };
    match ctx.coedge_count {
        1 => reduction = 2,
        2 if reduction == 0 => reduction = 1,
        _ => {}
    }
    if ctx.face_parameters {
        reduction = 0;
    }
    let (t0, t1) = (start.t, end.t);
    let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
    let breaks: Vec<f64> = all
        .iter()
        .map(|d| d.parameter)
        .filter(|&t| lo <= t && t <= hi)
        .collect();
    let tangent_breaks = all.iter().any(|d| d.order == 1);
    let grid = if grid_raw <= 0.5 { 512.0 } else { grid_raw };
    let cos_n = if s.normal_tol > 0.0 {
        let n = if s.normal_tol <= 1.0 {
            1.0
        } else {
            s.normal_tol
        };
        (n * std::f64::consts::PI / 180.0).cos()
    } else {
        0.0
    };
    let lim = Limits {
        dev2: s.surface_tol * s.surface_tol,
        cos_n,
        max_len: s.max_edge_length,
        max_len2: s.max_edge_length * s.max_edge_length,
        grid,
    };
    if !(0.0 < lim.max_len2 || 0.0 < lim.dev2 || 0.0 < lim.cos_n) {
        return Ok((Vec::new(), 0));
    }
    let mut sd = Subdivider {
        curve,
        rev: t1 < t0,
        lim,
        spline,
        span: t1 - t0,
        t0,
        t1,
        length: None,
        breaks,
        tangent_breaks,
        inited: false,
        use_chord: false,
        chord: -1.0,
        step: -1.0,
        min_frac: 1.0,
        threshold: (max_levels - reduction).max(2),
    };
    let floor = RESABS * RESABS * 100.0;
    let mut out = Vec::new();
    let mut flags: u32 = 0;
    let mut prev = *start;
    for &a in &ctx.forced {
        let (l, h) = if sd.rev {
            (end.t, prev.t)
        } else {
            (prev.t, end.t)
        };
        if !(RESNOR + l <= a && a <= h - RESNOR) {
            continue;
        }
        let q = position(curve, a)?;
        if len_sq(sub(prev.point, q.point)) < floor || len_sq(sub(q.point, end.point)) < floor {
            continue;
        }
        let q = sample(curve, a)?;
        let depth = if out.is_empty() && sd.rev {
            max_levels
        } else {
            max_levels - 1
        };
        flags |= sd.subdivide(&prev, &q, depth, min_levels, &mut out)?;
        out.push(q);
        prev = q;
    }
    let depth = if !out.is_empty() && sd.rev {
        max_levels - 1
    } else {
        max_levels
    };
    flags |= sd.subdivide(&prev, end, depth, min_levels, &mut out)?;
    if f64::from(1u32 << (max_levels & 0x1f)) * sd.min_frac < 1.0 {
        let k = (-sd.min_frac.ln() / std::f64::consts::LN_2).ceil() as i32;
        let extra = (1u32 << ((k - max_levels) & 0x1f)).wrapping_sub(1);
        if (flags as i32) < (extra as i32) {
            flags = extra;
        }
    }
    Ok((out, flags))
}
