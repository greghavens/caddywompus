//! Edges on one surface: distances, the crossings of a path along the surface, and which
//! side of its boundary a point of a face lies on.
//!
//! A path runs on the surface itself (a great circle of a sphere, one parameter line and
//! then the other of any other surface), so sides are decided where it first crosses an
//! edge, without unwrapping loops across seams or poles.

use cw_geom::intersect::even_samples;
use cw_geom::{Circle3D, Curve3D, Ellipse3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{BoundingBox3, Interval, Point2, Point3, Vector3};

use crate::conventions::KERNEL_POINT_TOL;

/// The distance under which points and curves of the two operands are one (cm).
pub(super) const TOL: f64 = KERNEL_POINT_TOL;

/// A bounded piece of a curve, sampled.
#[derive(Clone, Debug)]
pub(super) struct Edge {
    pub(super) curve: Curve3D,
    pub(super) range: Interval,
    pub(super) samples: Vec<(f64, Point3)>,
    pub(super) bounds: BoundingBox3,
    sag: f64,
}

/// The box grown by `by` on every side.
pub(super) fn grown(b: &BoundingBox3, by: f64) -> BoundingBox3 {
    let pad = Vector3::new(by, by, by);
    BoundingBox3 {
        min: b.min - pad,
        max: b.max + pad,
    }
}

/// An arc on its whole circle or ellipse, whose parameters continue past either end.
fn carrier(curve: Curve3D) -> Curve3D {
    match &curve {
        Curve3D::Arc(a) => Circle3D::create_with_reference(
            a.center(),
            a.normal(),
            a.reference_vector(),
            a.radius(),
        )
        .map_or(curve, Curve3D::Circle),
        Curve3D::EllipticalArc(a) => Curve3D::Ellipse(Ellipse3D::from_frame(
            a.center(),
            a.normal(),
            a.major_axis(),
            a.minor_axis(),
            a.major_radius(),
            a.minor_radius(),
        )),
        _ => curve,
    }
}

impl Edge {
    pub(super) fn new(curve: Curve3D, range: Interval) -> Option<Self> {
        let curve = carrier(curve);
        let n = match &curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => 1,
            Curve3D::Polyline(_) | Curve3D::Projected(_) => 512,
            _ => 48,
        };
        let at: Vec<f64> = if matches!(curve, Curve3D::Nurbs(_)) {
            even_samples(&curve, range)
        } else {
            (0..=n)
                .map(|k| range.start + range.length() * k as f64 / n as f64)
                .collect()
        };
        let mut samples = Vec::with_capacity(at.len());
        let mut sag: f64 = 0.0;
        for t in at {
            let p = curve.evaluate(t, 0).ok()?.point;
            if n > 1
                && let Some(&(s, q)) = samples.last()
            {
                let mid = curve.evaluate(0.5 * (s + t), 0).ok()?.point;
                sag = sag.max(mid.distance_to(q + (p - q) * 0.5));
            }
            samples.push((t, p));
        }
        let points: Vec<Point3> = samples.iter().map(|s| s.1).collect();
        let bounds = grown(&BoundingBox3::from_points(&points)?, 2.0 * sag + TOL);
        Some(Self {
            curve,
            range,
            samples,
            bounds,
            sag: 2.0 * sag,
        })
    }

    /// Parameters to follow the edge by on a surface.
    fn stops(&self) -> Vec<f64> {
        if self.samples.len() > 33 {
            self.samples.iter().map(|s| s.0).collect()
        } else {
            // A line's two ends say too little on a curved surface.
            (0..=32).map(|k| self.part(f64::from(k) / 32.0)).collect()
        }
    }

    pub(super) fn at(&self, t: f64) -> Point3 {
        self.curve
            .evaluate(t, 0)
            .map_or(self.samples[0].1, |d| d.point)
    }

    /// The point a fraction of the way along the parameter range.
    pub(super) fn part(&self, f: f64) -> f64 {
        self.range.start + self.range.length() * f
    }

    /// The unit direction of increasing parameter.
    pub(super) fn tangent(&self, t: f64) -> Vector3 {
        let d = |t: f64| self.curve.evaluate(t, 1).ok().map(|d| d.d1);
        d(t).and_then(Vector3::try_normalized).unwrap_or_else(|| {
            let h = 1e-6 * self.range.length();
            let (a, b) = ((t - h).max(self.range.start), (t + h).min(self.range.end));
            (self.at(b) - self.at(a)).normalized()
        })
    }

    pub(super) fn length(&self) -> f64 {
        self.samples
            .windows(2)
            .map(|w| w[0].1.distance_to(w[1].1))
            .sum()
    }

    pub(super) fn is_closed(&self) -> bool {
        self.samples[0]
            .1
            .distance_to(self.samples[self.samples.len() - 1].1)
            <= TOL
            && self.length() > 2.0 * TOL
    }

    /// The nearest parameter of the edge to `p` and its distance.
    pub(super) fn nearest(&self, p: Point3) -> (f64, f64) {
        let mut feet: Vec<(f64, f64)> = Vec::with_capacity(self.samples.len());
        let mut least = f64::INFINITY;
        for w in self.samples.windows(2) {
            let ((t0, a), (t1, b)) = (w[0], w[1]);
            let ab = b - a;
            let l = ab.length_squared();
            let f = if l > 0.0 {
                ((p - a).dot(ab) / l).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (a + ab * f).distance_to(p);
            least = least.min(d);
            feet.push((t0 + (t1 - t0) * f, d));
        }
        let mut best = (self.range.start, f64::INFINITY);
        for (t, _) in feet.into_iter().filter(|f| f.1 <= least + 2.0 * self.sag) {
            let mut t = t;
            let mut d = self.at(t).distance_to(p);
            for _ in 0..50 {
                let Ok(c) = self.curve.evaluate(t, 2) else {
                    break;
                };
                let w = p - c.point;
                // Newton where the distance curves upwards, a step along the tangent
                // elsewhere; halved until it comes nearer.
                let (slope, first) = (w.dot(c.d1), c.d1.length_squared());
                let second = first - w.dot(c.d2);
                let mut step = slope / if second > 0.1 * first { second } else { first };
                if !step.is_finite() {
                    break;
                }
                let mut moved = false;
                for _ in 0..20 {
                    let next = (t + step).clamp(self.range.start, self.range.end);
                    let e = self.at(next).distance_to(p);
                    if e < d {
                        moved = (next - t).abs() > 1e-15 * (1.0 + t.abs());
                        (t, d) = (next, e);
                        break;
                    }
                    step *= 0.5;
                }
                if !moved {
                    break;
                }
            }
            if d < best.1 {
                best = (t, d);
            }
        }
        for t in [self.range.start, self.range.end] {
            let d = self.at(t).distance_to(p);
            if d < best.1 {
                best = (t, d);
            }
        }
        best
    }
}

/// `x` moved by whole periods into `[−p/2, p/2]`.
fn wrapped(x: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) => x - p * (x / p).round(),
        None => x,
    }
}

/// The zeros of `h` between samples and whether each is a touch, where the count is open;
/// `None` where `h` has no value. `jump` is the step between two samples that is a seam, not a crossing.
fn zeros(
    h: &dyn Fn(f64) -> Option<f64>,
    samples: &[(f64, Option<f64>)],
    jump: f64,
    small: f64,
) -> Option<Vec<(f64, bool)>> {
    let mut out = Vec::new();
    let bisect = |mut a: f64, mut b: f64, fa: f64| {
        for _ in 0..60 {
            let m = 0.5 * (a + b);
            match h(m) {
                Some(v) if (v < 0.0) == (fa < 0.0) => a = m,
                _ => b = m,
            }
        }
        0.5 * (a + b)
    };
    for w in samples.windows(2) {
        let ((a, Some(fa)), (b, Some(fb))) = (w[0], w[1]) else {
            return None;
        };
        if (fa < 0.0) != (fb < 0.0) && (fa - fb).abs() < jump {
            out.push((bisect(a, b, fa), false));
        }
    }
    for w in samples.windows(3) {
        let ((a, Some(fa)), (m, Some(fm)), (b, Some(fb))) = (w[0], w[1], w[2]) else {
            return None;
        };
        let s = if fm < 0.0 { -1.0 } else { 1.0 };
        let bend = (fa + fb - 2.0 * fm).abs();
        // Only where the parabola through the three can reach zero.
        if fa * s < fm * s
            || fb * s < fm * s
            || (fa - fm).abs().max((fb - fm).abs()) >= jump
            || fm.abs() > bend
        {
            continue;
        }
        let g = |t: f64| h(t).map_or(f64::INFINITY, |v| v * s);
        let (mut lo, mut hi) = (a, b);
        let ratio = 0.618_033_988_749_894_9;
        for _ in 0..60 {
            let (c, d) = (hi - (hi - lo) * ratio, lo + (hi - lo) * ratio);
            if g(c) < g(d) {
                hi = d;
            } else {
                lo = c;
            }
        }
        let mut t = 0.5 * (lo + hi);
        if g(m) < g(t) {
            t = m;
        }
        let v = g(t);
        if v.abs() <= small {
            out.push((t, true));
        } else if v < 0.0 {
            out.push((bisect(t, a, v * s), false));
            out.push((bisect(t, b, v * s), false));
        }
    }
    Some(out)
}

/// One crossing of an edge by a path.
#[derive(Clone, Copy, Debug)]
pub(super) struct Crossing {
    pub(super) edge: usize,
    /// Whether the path comes from the left of the edge, run by increasing parameter and
    /// seen against the sheet's normal.
    pub(super) from_left: bool,
}

/// A point of an edge.
#[derive(Clone, Copy, Debug)]
pub(super) struct OnEdge {
    pub(super) edge: usize,
    pub(super) t: f64,
}

/// Where a point lies against a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Place {
    Inside,
    Outside,
    /// On this edge of the sheet, at this parameter.
    Boundary(usize, f64),
}

/// Edges on a surface.
#[derive(Clone, Debug)]
pub(super) struct Sheet {
    pub(super) surface: Surface,
    /// Whether the sheet's normal runs opposite the surface's.
    pub(super) flip: bool,
    pub(super) edges: Vec<Edge>,
    /// The parameters of each edge's samples.
    maps: Vec<Vec<(f64, Option<Point2>)>>,
}

/// A piece of path: the direction of travel and place along the path of points on it.
struct Leg {
    /// True when `u` varies.
    along_u: bool,
    fixed: f64,
    from: f64,
    to: f64,
}

/// The ways round a path can take.
const WAYS: u8 = 16;

impl Sheet {
    pub(super) fn new(surface: Surface, flip: bool, edges: Vec<Edge>) -> Self {
        let mut sheet = Self {
            surface,
            flip,
            edges,
            maps: Vec::new(),
        };
        if !matches!(sheet.surface, Surface::Sphere(_)) {
            sheet.maps = sheet
                .edges
                .iter()
                .map(|e| {
                    e.stops()
                        .into_iter()
                        .map(|t| (t, sheet.uv(e.at(t))))
                        .collect()
                })
                .collect();
        }
        sheet
    }

    fn uv(&self, p: Point3) -> Option<Point2> {
        match &self.surface {
            Surface::Nurbs(s) => Some(s.closest_parameters(p)),
            s => s.parameter_at_point(p).ok(),
        }
    }

    /// The sheet's unit normal at a point of the surface.
    pub(super) fn normal(&self, p: Point3) -> Vector3 {
        let n = match &self.surface {
            Surface::Nurbs(s) => self.surface.normal_at_parameter(s.closest_parameters(p)),
            s => s.normal_at_point(p),
        }
        .unwrap_or(Vector3::new(0.0, 0.0, 0.0));
        if self.flip { -n } else { n }
    }

    /// The apex of a cone.
    pub(super) fn apex(&self) -> Option<Point3> {
        match &self.surface {
            Surface::Cone(c) => Some(c.apex()),
            Surface::EllipticalCone(c) => Some(c.apex()),
            _ => None,
        }
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
    }

    fn size(&self) -> f64 {
        self.edges
            .iter()
            .map(|e| e.bounds.size().length())
            .fold(TOL, f64::max)
    }

    /// The crossing of edge `on` by a path travelling along `d`; `None` when it runs
    /// almost along the edge.
    fn crossing(&self, on: OnEdge, d: Vector3) -> Option<Crossing> {
        let e = &self.edges[on.edge];
        let p = e.at(on.t);
        let left = self.normal(p).cross(e.tangent(on.t));
        let s = left.dot(d.try_normalized()?);
        (s.abs() > 1e-3).then_some(Crossing {
            edge: on.edge,
            from_left: s < 0.0,
        })
    }

    /// The edges a path from `from` to the point `to` of an edge crosses, in order, the
    /// arrival last. A path from a point of an edge (`start`) begins with the crossing that
    /// leaves it. `None` when the path meets a vertex or runs along an edge: another way
    /// round or another target decides then.
    pub(super) fn crossings(
        &self,
        from: Point3,
        start: Option<OnEdge>,
        to: OnEdge,
        way: u8,
    ) -> Option<Vec<Crossing>> {
        let target = self.edges[to.edge].at(to.t);
        if let Surface::Sphere(s) = &self.surface {
            let c = s.origin();
            let x = (from - c).try_normalized()?;
            let q = (target - c).try_normalized()?;
            let across = q - x * q.dot(x);
            if across.length() < 1e-6 {
                return None;
            }
            let y = across.normalized() * if way & 1 == 0 { 1.0 } else { -1.0 };
            if way > 1 {
                return None;
            }
            let m = x.cross(y);
            let angle = |p: Point3| {
                let w = p - c;
                w.dot(y).atan2(w.dot(x)).rem_euclid(std::f64::consts::TAU)
            };
            let end = angle(target);
            let mut hits = Vec::new();
            for (k, e) in self.edges.iter().enumerate() {
                let h = |t: f64| Some((e.at(t) - c).dot(m));
                let samples: Vec<(f64, Option<f64>)> =
                    e.stops().into_iter().map(|t| (t, h(t))).collect();
                for (t, touch) in zeros(&h, &samples, f64::INFINITY, 1e-9 * s.radius())? {
                    let p = e.at(t);
                    if touch {
                        if angle(p) <= end + 1e-6 || angle(p) >= std::f64::consts::TAU - 1e-6 {
                            return None;
                        }
                        continue;
                    }
                    hits.push((angle(p), OnEdge { edge: k, t }, m.cross(p - c)));
                }
            }
            return self.ordered(from, start, Some(to), end, hits, (y, m.cross(q)));
        }
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        let mut a = self.uv(from)?;
        let mut b = self.uv(target)?;
        if let Some(tip) = self.apex() {
            // Every angle is the apex's.
            if tip.distance_to(from) <= TOL {
                a.y = b.y;
            } else if tip.distance_to(target) <= TOL {
                b.y = a.y;
            }
        }
        let mut step = Point2::new(wrapped(b.x - a.x, pu), wrapped(b.y - a.y, pv));
        for (bit, s, p) in [(2, &mut step.x, pu), (4, &mut step.y, pv)] {
            if way & bit != 0 {
                *s -= p? * if *s < 0.0 { -1.0 } else { 1.0 };
            }
        }
        // One parameter then the other, or half the one, the other, and the rest: a rim is
        // left and reached across it.
        let u_first = way & 1 == 0;
        // Where the ends share the first parameter the way round leaves it for a while.
        let part = |from: f64, step: f64, range: Interval| {
            let reach = if range.is_bounded() {
                range.length()
            } else {
                1.0
            };
            if way & 8 == 0 {
                from + step
            } else if step.abs() > 1e-3 * reach {
                from + 0.47 * step
            } else if from + 0.07 * reach < range.end {
                from + 0.07 * reach
            } else {
                from - 0.07 * reach
            }
        };
        let half = if u_first {
            Point2::new(part(a.x, step.x, self.surface.u_range()), a.y + step.y)
        } else {
            Point2::new(a.x + step.x, part(a.y, step.y, self.surface.v_range()))
        };
        let end = Point2::new(a.x + step.x, a.y + step.y);
        let u = |fixed: f64, from: f64, to: f64| Leg {
            along_u: true,
            fixed,
            from,
            to,
        };
        let v = |fixed: f64, from: f64, to: f64| Leg {
            along_u: false,
            fixed,
            from,
            to,
        };
        let legs = if u_first {
            [
                u(a.y, a.x, half.x),
                v(half.x, a.y, end.y),
                u(end.y, half.x, end.x),
            ]
        } else {
            [
                v(a.x, a.y, half.y),
                u(half.y, a.x, end.x),
                v(end.x, half.y, end.y),
            ]
        };
        self.along_legs(from, start, Some(to), &legs)
    }

    /// The edges a whole parameter line of a surface closed that way crosses, in order round
    /// it; the line lies a fraction `at` of the way across the other parameter.
    pub(super) fn round(&self, at: f64, along_u: bool) -> Option<Vec<Crossing>> {
        let (ur, vr) = (self.surface.u_range(), self.surface.v_range());
        let (along, across) = if along_u { (ur, vr) } else { (vr, ur) };
        let fixed = across.start + across.length() * at;
        let from = along.start + along.length() * (0.7 * at + 0.1);
        let leg = Leg {
            along_u,
            fixed,
            from,
            to: from + along.length(),
        };
        let uv = if along_u {
            Point2::new(from, fixed)
        } else {
            Point2::new(fixed, from)
        };
        self.along_legs(self.surface.point_at(uv).ok()?, None, None, &[leg])
    }

    fn along_legs(
        &self,
        from: Point3,
        start: Option<OnEdge>,
        to: Option<OnEdge>,
        legs: &[Leg],
    ) -> Option<Vec<Crossing>> {
        let (pu, pv) = (self.surface.period_u(), self.surface.period_v());
        let (ur, vr) = (self.surface.u_range(), self.surface.v_range());
        let direction = |along_u: bool, uv: Point2, sign: f64| -> Option<Vector3> {
            let d = self.surface.evaluate(uv, 1).ok()?;
            Some(if along_u { d.du } else { d.dv } * sign)
        };
        let mut hits = Vec::new();
        let mut done = 0.0;
        let mut ends = (None, None);
        for leg in legs {
            let total = leg.to - leg.from;
            if total.abs() < 1e-12 {
                continue;
            }
            let sign = total.signum();
            let (period, other, reach) = if leg.along_u {
                (pu, pv, vr)
            } else {
                (pv, pu, ur)
            };
            let jump = other.map_or_else(
                || {
                    if reach.is_bounded() {
                        0.5 * reach.length()
                    } else {
                        f64::INFINITY
                    }
                },
                |p| 0.5 * p,
            );
            let split = |q: Point2| if leg.along_u { (q.x, q.y) } else { (q.y, q.x) };
            let place = |s: f64| {
                if leg.along_u {
                    Point2::new(s, leg.fixed)
                } else {
                    Point2::new(leg.fixed, s)
                }
            };
            let begin = direction(leg.along_u, place(leg.from), sign);
            ends.0 = ends.0.or(begin);
            ends.1 = direction(leg.along_u, place(leg.to), sign);
            for (k, e) in self.edges.iter().enumerate() {
                let off = |q: Point2| wrapped(split(q).1 - leg.fixed, other);
                let h = |t: f64| self.uv(e.at(t)).map(off);
                let samples: Vec<(f64, Option<f64>)> =
                    self.maps[k].iter().map(|&(t, q)| (t, q.map(off))).collect();
                // An edge along the path decides nothing; one further on along the same
                // line is not met.
                if samples.iter().all(|s| s.1.is_some_and(|v| v.abs() < 1e-9)) {
                    let clear = self.maps[k].iter().all(|(_, q)| {
                        q.is_some_and(|q| {
                            let s = (split(q).0 - leg.from) * sign;
                            match period {
                                Some(p) => {
                                    let s = s.rem_euclid(p);
                                    s > total.abs() + 1e-6 && s < p - 1e-6
                                }
                                None => s > total.abs() + 1e-6 || s < -1e-6,
                            }
                        })
                    });
                    if clear {
                        continue;
                    }
                    return None;
                }
                for (t, touch) in zeros(&h, &samples, jump, 1e-10)? {
                    let q = self.uv(e.at(t))?;
                    if off(q).abs() > 1e-6 {
                        continue; // a jump over a seam
                    }
                    let mut s = (split(q).0 - leg.from) * sign;
                    if let Some(p) = period {
                        s = s.rem_euclid(p);
                    }
                    if touch {
                        if s <= total.abs() + 1e-6
                            && (s >= -1e-6 || period.is_some_and(|p| s >= p - 1e-6))
                        {
                            return None;
                        }
                        continue;
                    }
                    if s >= 0.0 && s <= total.abs() {
                        let d = direction(leg.along_u, q, sign)?;
                        hits.push((done + s, OnEdge { edge: k, t }, d));
                    }
                }
            }
            done += total.abs();
        }
        self.ordered(from, start, to, done, hits, (ends.0?, ends.1?))
    }

    fn ordered(
        &self,
        from: Point3,
        start: Option<OnEdge>,
        to: Option<OnEdge>,
        end: f64,
        mut hits: Vec<(f64, OnEdge, Vector3)>,
        travel: (Vector3, Vector3),
    ) -> Option<Vec<Crossing>> {
        let near = 1e-7 * (1.0 + self.size());
        let target = to.map(|to| (to.edge, self.edges[to.edge].at(to.t)));
        hits.retain(|&(s, on, _)| {
            let p = self.edges[on.edge].at(on.t);
            let own = start.is_some_and(|o| o.edge == on.edge) && p.distance_to(from) <= near;
            let last = target.is_some_and(|(e, q)| on.edge == e && p.distance_to(q) <= near);
            s <= end && !own && !last
        });
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut out = Vec::new();
        if let Some(on) = start {
            out.push(self.crossing(on, travel.0)?);
        }
        for (_, on, d) in hits {
            let e = &self.edges[on.edge];
            let p = e.at(on.t);
            let vertex = !e.is_closed() || e.range.length() < 1e-9;
            if vertex
                && (p.distance_to(e.samples[0].1) <= near
                    || p.distance_to(e.samples[e.samples.len() - 1].1) <= near)
            {
                return None;
            }
            out.push(self.crossing(on, d)?);
        }
        if let Some(to) = to {
            out.push(self.crossing(to, travel.1)?);
        }
        Some(out)
    }

    /// The nearest edge to `p`, its parameter and distance.
    pub(super) fn nearest(&self, p: Point3) -> Option<(usize, f64, f64)> {
        self.edges
            .iter()
            .enumerate()
            .map(|(k, e)| {
                let (t, d) = e.nearest(p);
                (k, t, d)
            })
            .min_by(|a, b| a.2.total_cmp(&b.2))
    }

    /// The nearest edge within `band` of `p`.
    pub(super) fn on_edge(&self, p: Point3, band: f64) -> Option<(usize, f64, f64)> {
        self.edges
            .iter()
            .enumerate()
            .filter(|(_, e)| grown(&e.bounds, band).contains(p))
            .map(|(k, e)| {
                let (t, d) = e.nearest(p);
                (k, t, d)
            })
            .filter(|n| n.2 <= band)
            .min_by(|a, b| a.2.total_cmp(&b.2))
    }

    /// The first decided path from `from` to an edge `wanted` accepts.
    pub(super) fn reach(
        &self,
        from: Point3,
        start: Option<OnEdge>,
        wanted: &dyn Fn(usize) -> bool,
    ) -> Option<Vec<Crossing>> {
        for f in [0.419_7, 0.683_1, 0.237_9, 0.871_3, 0.093_7, 0.536_1] {
            for edge in (0..self.edges.len()).filter(|&k| wanted(k)) {
                let to = OnEdge {
                    edge,
                    t: self.edges[edge].part(f),
                };
                for way in 0..WAYS {
                    if let Some(c) = self.crossings(from, start, to, way) {
                        return Some(c);
                    }
                }
            }
        }
        None
    }
}
