//! Where two curves touch: a point they have in common with parallel directions there,
//! whatever their kinds and planes. A line counts as long as it goes on, an arc as the whole
//! circle or ellipse it is part of; a conic or spline ends where it ends.
//!
//! What is looked for are the pairs of places with parallel directions and the gap between
//! them square to these: where the curves touch, or would after a move along the gap. The
//! places with a given direction have a closed form on a line, a circle, an ellipse and a
//! conic. On another curve they are roots between places so close that the direction turns
//! one way and little from one to the next, which the turning itself spaces out: a long
//! narrow curve has as many of them as a round one. That leaves one unknown, the place on
//! one curve, whose roots are bracketed the same way. Nothing depends on size or shape.

use std::sync::Arc;

use cw_geom::Curve3D;
use cw_math::{CurveEvaluator, Point3, Vector3};

use crate::contact::Round;
use crate::entity::CurveGeometry;

/// The largest gap (cm) and the largest sine of the angle of curves that touch.
const TOUCH_TOL: f64 = 1e-7;
/// The most a direction turns between neighbouring places of a curve (radians).
const TURN: f64 = 0.1;
/// Directions nearer to each other than this are one, to rounding.
const SAME_WAY: f64 = 1e-12;

/// A curve to touch, with its places by parameter.
#[derive(Clone, Debug)]
pub(crate) enum Carrier {
    /// A point and the unit direction; the parameter is the distance from the point.
    Line(Point3, Vector3),
    Round(Round),
    Other(Arc<Course>),
}

/// A conic or spline, with what the search needs to know of it.
#[derive(Debug)]
pub(crate) struct Course {
    curve: Curve3D,
    low: f64,
    high: f64,
    /// Places along it, and the unit direction at each.
    marks: Vec<(f64, Vector3)>,
    /// The normal of its plane, if it lies in one and is not straight.
    normal: Option<Vector3>,
    /// Where it bends from one side to the other.
    bends: Vec<f64>,
    /// The parts that are straight.
    straights: Vec<(f64, f64)>,
    /// The directions along a conic, as the coefficients of (1-t)^2, t(1-t) and t^2.
    conic: Option<[Vector3; 3]>,
}

/// A place on a curve: the point, the unit direction, the length per parameter and the
/// curvature vector.
#[derive(Clone, Copy, Debug)]
struct Jet {
    point: Point3,
    way: Vector3,
    speed: f64,
    curvature: Vector3,
}

/// Where `f` is zero between `low` and `high`, which it has other signs at, to the last
/// digits: false position where that closes in fast, else halving.
fn root(f: impl Fn(f64) -> Option<f64>, low: (f64, f64), high: (f64, f64)) -> f64 {
    let ((mut a, mut fa), (mut b, mut fb)) = (low, high);
    for turn in 0..200 {
        let width = b - a;
        let halved = a + width / 2.0;
        if halved == a || halved == b {
            break;
        }
        let straight = a - fa * width / (fb - fa);
        let x = if turn % 3 == 2 || !(straight - a > 0.0 && b - straight > 0.0) {
            halved
        } else {
            straight
        };
        let Some(fx) = f(x) else { break };
        if fx == 0.0 {
            return x;
        }
        if (fx > 0.0) == (fa > 0.0) {
            (a, fa) = (x, fx);
        } else {
            (b, fb) = (x, fx);
        }
    }
    if fa.abs() <= fb.abs() { a } else { b }
}

/// [`root`] of a function that comes with its rate: Newton steps, kept between the ends.
fn steep_root(f: impl Fn(f64) -> Option<(f64, f64)>, low: (f64, f64), high: (f64, f64)) -> f64 {
    let ((mut a, fa), (mut b, _)) = (low, high);
    let mut x = f64::midpoint(a, b);
    for turn in 0..100 {
        let Some((fx, rate)) = f(x) else { break };
        if fx == 0.0 {
            return x;
        }
        if (fx > 0.0) == (fa > 0.0) {
            a = x;
        } else {
            b = x;
        }
        let next = x - fx / rate;
        let next = if next > a && next < b && turn % 8 != 7 {
            next
        } else {
            f64::midpoint(a, b)
        };
        if (next - x).abs() <= 2.0 * f64::EPSILON * x.abs().max(b - a) || next == a || next == b {
            return next;
        }
        x = next;
    }
    x
}

/// Where `f` is least between `low` and `high`, by golden sections.
fn least_between(f: impl Fn(f64) -> f64, mut low: f64, mut high: f64) -> f64 {
    let ratio = (5_f64.sqrt() - 1.0) / 2.0;
    for _ in 0..90 {
        let (p, q) = (high - (high - low) * ratio, low + (high - low) * ratio);
        if f(p) <= f(q) {
            high = q;
        } else {
            low = p;
        }
    }
    (low + high) / 2.0
}

/// The angle between two unit directions.
fn angle(a: Vector3, b: Vector3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

impl Course {
    fn of(curve: Curve3D, low: f64, high: f64) -> Self {
        let mut course = Self {
            curve,
            low,
            high,
            marks: Vec::new(),
            normal: None,
            bends: Vec::new(),
            straights: Vec::new(),
            conic: None,
        };
        // Every span between knots is smooth: it is looked at by itself.
        let (mut breaks, mut each) = (vec![low, high], 16);
        if let Curve3D::Nurbs(n) = &course.curve {
            breaks.extend(n.knots().iter().filter(|k| **k > low && **k < high));
            each = 2 * n.degree() + 2;
            if n.degree() == 2 && n.control_point_count() == 3 {
                let (p, w) = (n.control_points(), n.weights().unwrap_or(vec![1.0; 3]));
                course.conic = Some([
                    (p[1] - p[0]) * (w[0] * w[1]),
                    (p[2] - p[0]) * (w[0] * w[2]),
                    (p[2] - p[1]) * (w[1] * w[2]),
                ]);
            }
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
        for span in breaks.windows(2) {
            #[allow(clippy::cast_precision_loss)]
            for i in 0..each {
                let at = |i: usize| span[0] + (span[1] - span[0]) * i as f64 / each as f64;
                course.mark(at(i), if i + 1 == each { span[1] } else { at(i + 1) }, 0);
            }
        }
        if let Some(last) = course.jet(high) {
            course.marks.push((high, last.way));
        }
        course.find_plane();
        course.find_bends();
        course
    }

    /// Notes the places from `low` on up to `high`, without that one.
    fn mark(&mut self, low: f64, high: f64, depth: u32) {
        let middle = f64::midpoint(low, high);
        let (Some(a), Some(m), Some(b)) = (self.jet(low), self.jet(middle), self.jet(high)) else {
            return;
        };
        let turns = angle(a.way, m.way).max(angle(m.way, b.way));
        if turns > TURN / 2.0 && depth < 60 && middle > low && middle < high {
            self.mark(low, middle, depth + 1);
            self.mark(middle, high, depth + 1);
        } else {
            self.marks.push((low, a.way));
        }
    }

    fn jet(&self, t: f64) -> Option<Jet> {
        let on = t.clamp(self.low, self.high);
        let e = self.curve.evaluate(on, 2).ok()?;
        let speed = e.d1.length();
        let way = e.d1.try_normalized()?;
        // Past an end it goes on straight: the distance to the end counts.
        let past = t - on;
        let curvature = if past == 0.0 {
            (e.d2 - way * e.d2.dot(way)) * (1.0 / (speed * speed))
        } else {
            Vector3::ZERO
        };
        Some(Jet {
            point: e.point + e.d1 * past,
            way,
            speed,
            curvature,
        })
    }

    fn find_plane(&mut self) {
        let ways: Vec<Vector3> = self.marks.iter().map(|m| m.1).collect();
        let Some(first) = ways.first().copied() else {
            return;
        };
        let across = |w: &Vector3| first.cross(*w);
        let Some(most) = ways
            .iter()
            .max_by(|a, b| across(a).length().total_cmp(&across(b).length()))
        else {
            return;
        };
        if across(most).length() <= SAME_WAY {
            return;
        }
        let normal = across(most).normalized();
        if ways.iter().all(|w| w.dot(normal).abs() <= 1e-10) {
            self.normal = Some(normal);
        }
    }

    fn find_bends(&mut self) {
        // The straight parts.
        let mut run: Option<(f64, f64)> = None;
        for w in self.marks.clone().windows(2) {
            let ((a, d), (b, e)) = (w[0], w[1]);
            let straight = |t: f64| self.jet(t).is_some_and(|j| angle(d, j.way) <= SAME_WAY);
            let (third, two) = (a + (b - a) / 3.0, a + (b - a) / 1.5);
            if angle(d, e) <= SAME_WAY && straight(third) && straight(two) {
                run = Some(run.map_or((a, b), |r| (r.0, b)));
            } else {
                self.straights.extend(run.take());
            }
        }
        self.straights.extend(run);
        // Where the curvature changes sides.
        let Some(n) = self.normal else {
            return;
        };
        let side = |t: f64| self.jet(t).map(|j| j.curvature.dot(n.cross(j.way)));
        let mut found = Vec::new();
        for w in self.marks.windows(2) {
            let (a, b) = (w[0].0, w[1].0);
            if let (Some(fa), Some(fb)) = (side(a), side(b))
                && (fa > 0.0) != (fb > 0.0)
                && fa != 0.0
            {
                let at = if fb == 0.0 {
                    b
                } else {
                    root(side, (a, fa), (b, fb))
                };
                found.push(at);
            }
        }
        for t in &found {
            if let Some(j) = self.jet(*t) {
                self.marks.push((*t, j.way));
            }
        }
        self.marks.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.bends = found;
    }

    /// The places where the curve runs along `way`, either way.
    fn parallel(&self, way: Vector3) -> Vec<f64> {
        let mut out = Vec::new();
        let Some(n) = self.normal else {
            return self.nearly_parallel(way);
        };
        let Some(across) = n.cross(way).try_normalized() else {
            return out;
        };
        if let Some([a, b, c]) = self.conic.map(|c| c.map(|v| v.dot(across))) {
            // a (1-t)^2 + b t (1-t) + c t^2, by the ratio of t to 1-t.
            let d = b * b - 4.0 * a * c;
            if d >= 0.0 {
                let q = -0.5 * (b + d.sqrt().copysign(b));
                for (up, down) in [(q, c), (a, q)] {
                    let t = up / (up + down);
                    if t.is_finite() {
                        out.push(self.low + (self.high - self.low) * t);
                    }
                }
            }
            out.retain(|t| (self.low..=self.high).contains(t));
        } else {
            for w in self.marks.windows(2) {
                let (fa, fb) = (w[0].1.dot(across), w[1].1.dot(across));
                if fa == 0.0 {
                    out.push(w[0].0);
                } else if fb != 0.0 && (fa > 0.0) != (fb > 0.0) {
                    let f = |t: f64| {
                        let j = self.jet(t)?;
                        Some((j.way.dot(across), j.curvature.dot(across) * j.speed))
                    };
                    out.push(steep_root(f, (w[0].0, fa), (w[1].0, fb)));
                }
            }
        }
        // The direction turns back at a bend, and ends at an end: there it may be reached
        // without being passed.
        for t in [self.low, self.high].iter().chain(&self.bends) {
            if self
                .jet(*t)
                .is_some_and(|j| j.way.dot(across).abs() <= TOUCH_TOL)
            {
                out.push(*t);
            }
        }
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }

    /// The places of a curve out of any plane where its direction comes nearest to `way`.
    fn nearly_parallel(&self, way: Vector3) -> Vec<f64> {
        let off = |w: Vector3| w.cross(way).length();
        let n = self.marks.len();
        if n == 0 || off(self.marks[0].1) <= SAME_WAY && self.straights.len() == 1 {
            return Vec::new();
        }
        let value = |i: usize| off(self.marks[i].1);
        (0..n)
            .filter(|&i| {
                (i == 0 || value(i) < value(i - 1)) && (i + 1 == n || value(i) <= value(i + 1))
            })
            .map(|i| {
                let (low, high) = (i.saturating_sub(1), (i + 1).min(n - 1));
                least_between(
                    |t| self.jet(t).map_or(f64::INFINITY, |j| off(j.way)),
                    self.marks[low].0,
                    self.marks[high].0,
                )
            })
            .collect()
    }
}

impl Carrier {
    pub(crate) fn of(g: &CurveGeometry) -> Option<Self> {
        if let CurveGeometry::Line(l) = g {
            return Some(Self::Line(l.start(), l.direction().try_normalized()?));
        }
        if let Some(round) = Round::of(g) {
            return Some(Self::Round(round));
        }
        let curve = g.to_curve3d()?;
        let (low, high) = curve.parameter_extents()?;
        Some(Self::Other(Arc::new(Course::of(curve, low, high))))
    }

    fn jet(&self, t: f64) -> Option<Jet> {
        match self {
            Self::Line(p, d) => Some(Jet {
                point: *p + *d * t,
                way: *d,
                speed: 1.0,
                curvature: Vector3::ZERO,
            }),
            Self::Round(r) => {
                let (point, d1, d2) = r.at(t);
                let (speed, way) = (d1.length(), d1.try_normalized()?);
                Some(Jet {
                    point,
                    way,
                    speed,
                    curvature: (d2 - way * d2.dot(way)) * (1.0 / (speed * speed)),
                })
            }
            Self::Other(c) => c.jet(t),
        }
    }

    /// A place, no further than the ends of the curve.
    fn kept(&self, t: f64) -> f64 {
        match self {
            Self::Other(c) => t.clamp(c.low, c.high),
            _ => t,
        }
    }

    /// The places where the curve runs along `way`, either way; none for a line, which does
    /// so everywhere or nowhere.
    fn parallel(&self, way: Vector3) -> Vec<f64> {
        match self {
            Self::Line(..) => Vec::new(),
            Self::Round(r) => r.parallel(way),
            Self::Other(c) => c.parallel(way),
        }
    }

    /// The place near `near` where the curve runs along `way`.
    fn parallel_near(&self, way: Vector3, near: f64) -> Option<f64> {
        if let Self::Other(_) = self {
            let mut t = near;
            for _ in 0..8 {
                let j = self.jet(t)?;
                let (off, rate) = (j.way.cross(way), j.curvature.cross(way) * j.speed);
                let step = off.dot(rate) / rate.dot(rate);
                if !step.is_finite() {
                    break;
                }
                let next = self.kept(t - step);
                if (next - t).abs() <= 1e-15 * (1.0 + t.abs()) {
                    return Some(next);
                }
                t = next;
            }
        }
        let turn = |t: f64| match self {
            Self::Round(_) => {
                let d = (t - near).rem_euclid(std::f64::consts::TAU);
                d.min(std::f64::consts::TAU - d)
            }
            _ => (t - near).abs(),
        };
        self.parallel(way)
            .into_iter()
            .min_by(|a, b| turn(*a).total_cmp(&turn(*b)))
    }

    /// Places all along the curve.
    fn places(&self) -> Vec<f64> {
        match self {
            Self::Line(..) => Vec::new(),
            Self::Round(_) => (0..64)
                .map(|i| std::f64::consts::TAU * f64::from(i) / 64.0)
                .collect(),
            Self::Other(c) => c.marks.iter().map(|m| m.0).collect(),
        }
    }

    /// The ends and the bends, where the direction stops or turns back.
    fn turning(&self) -> Vec<f64> {
        match self {
            Self::Other(c) => [c.low, c.high].into_iter().chain(c.bends.clone()).collect(),
            _ => Vec::new(),
        }
    }

    fn straights(&self) -> &[(f64, f64)] {
        match self {
            Self::Other(c) => &c.straights,
            _ => &[],
        }
    }

    fn normal(&self) -> Option<Vector3> {
        match self {
            Self::Line(..) => None,
            Self::Round(r) => Some(r.normal()),
            Self::Other(c) => c.normal,
        }
    }

    /// How far the curve reaches, none for a line.
    fn size(&self) -> f64 {
        let Some(first) = self.jet(0.0).map(|j| j.point) else {
            return 0.0;
        };
        self.places()
            .into_iter()
            .filter_map(|t| self.jet(t))
            .map(|j| j.point.distance_to(first))
            .fold(0.0, f64::max)
    }
}

/// What keeps two curves from touching at a place of each: the gap between the places, and
/// the cross product of the unit directions there.
pub(crate) fn error_at(a: &Carrier, b: &Carrier, places: [f64; 2]) -> Option<[Vector3; 2]> {
    let (p, q) = (a.jet(places[0])?, b.jet(places[1])?);
    Some([p.point - q.point, p.way.cross(q.way)])
}

/// Whether two curves are one: then they touch nowhere in particular.
pub(crate) fn is_same(a: &Carrier, b: &Carrier) -> bool {
    match (a, b) {
        (Carrier::Line(p, d), Carrier::Line(q, e)) => {
            d.cross(*e).length() <= TOUCH_TOL && (*q - *p).cross(*d).length() <= TOUCH_TOL
        }
        (Carrier::Round(a), Carrier::Round(b)) => a.is_same(b),
        _ => false,
    }
}

/// The pairs of places with parallel directions and the gap square to them, or as nearly so
/// as curves in different planes come; the nearest to touching first.
pub(crate) fn near_touches(a: &Carrier, b: &Carrier) -> Vec<[f64; 2]> {
    let size = a.size().max(b.size());
    let mut found: Vec<([f64; 2], [Point3; 2], f64)> = Vec::new();
    for places in candidates(a, b) {
        let places = settled(a, b, places).unwrap_or(places);
        let places = [a.kept(places[0]), b.kept(places[1])];
        let (Some(p), Some(q)) = (a.jet(places[0]), b.jet(places[1])) else {
            continue;
        };
        let new = found
            .iter()
            .all(|(_, [o, r], _)| o.distance_to(p.point).max(r.distance_to(q.point)) > 1e-8 * size);
        if new {
            let error = (p.point - q.point).length() + size * p.way.cross(q.way).length();
            found.push((places, [p.point, q.point], error));
        }
    }
    found.sort_by(|a, b| a.2.total_cmp(&b.2));
    found.into_iter().map(|(places, ..)| places).collect()
}

/// The pair of places that `near` has become after the curves changed a little.
pub(crate) fn followed(a: &Carrier, b: &Carrier, near: [f64; 2]) -> Option<[f64; 2]> {
    settled(a, b, near).or_else(|| {
        let (p, q) = (a.jet(near[0])?, b.jet(near[1])?);
        let far = |places: &[f64; 2]| {
            let (Some(o), Some(r)) = (a.jet(places[0]), b.jet(places[1])) else {
                return f64::INFINITY;
            };
            o.point.distance_to(p.point) + r.point.distance_to(q.point)
        };
        near_touches(a, b)
            .into_iter()
            .min_by(|a, b| far(a).total_cmp(&far(b)))
    })
}

/// Whether two curves touch.
pub(crate) fn touch(a: &Carrier, b: &Carrier) -> bool {
    !is_same(a, b)
        && near_touches(a, b).into_iter().any(|places| {
            error_at(a, b, places).is_some_and(|e| e.iter().all(|v| v.length() <= TOUCH_TOL))
        })
}

/// Places of two curves that run the same way, or nearly.
#[derive(Clone, Copy, Debug)]
struct Pair {
    /// The place on the second curve.
    t: f64,
    /// Whether they run the same way and not opposite ways.
    same: bool,
    /// The gap along the common direction, and the sine between the two.
    along: f64,
    turned: f64,
    /// Whether they bend nearly alike.
    alike: bool,
}

fn candidates(a: &Carrier, b: &Carrier) -> Vec<[f64; 2]> {
    let turned = |places: Vec<[f64; 2]>| places.into_iter().map(|[s, t]| [t, s]).collect();
    let mut out = match (a, b) {
        (Carrier::Line(..), Carrier::Line(..)) => return Vec::new(),
        (Carrier::Line(..), _) => return turned(candidates(b, a)),
        (_, Carrier::Line(o, d)) => {
            let along = |s: f64| a.jet(s).map(|j| [s, (j.point - *o).dot(*d)]);
            let mut places = a.parallel(*d);
            places.extend(a.turning());
            places.into_iter().filter_map(along).collect()
        }
        // The places of a round curve by direction need no search: it is the inner one.
        (Carrier::Round(_), Carrier::Other(_)) => return turned(candidates(b, a)),
        _ => between(a, b),
    };
    if out.is_empty() {
        // Nothing stands out, as with circles of one centre, or a line square to a plane.
        for s in a.places().into_iter().step_by(8) {
            let Some(j) = a.jet(s) else { continue };
            if let Carrier::Line(o, d) = b {
                out.push([s, (j.point - *o).dot(*d)]);
            }
            out.extend(b.parallel(j.way).into_iter().map(|t| [s, t]));
        }
        out.truncate(8);
    }
    out
}

/// The candidates of two curves that are not lines.
fn between(a: &Carrier, b: &Carrier) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    // Where the direction of one stops or turns back.
    for t in b.turning() {
        if let Some(j) = b.jet(t) {
            out.extend(a.parallel(j.way).into_iter().map(|s| [s, t]));
        }
    }
    for s in a.turning() {
        if let Some(j) = a.jet(s) {
            out.extend(b.parallel(j.way).into_iter().map(|t| [s, t]));
        }
    }
    // Against the straight parts, as against a line.
    let straight = |one: &Carrier, other: &Carrier| -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for (low, high) in one.straights() {
            let Some(j) = one.jet(*low) else { continue };
            for s in other.parallel(j.way) {
                let Some(p) = other.jet(s).map(|o| o.point) else {
                    continue;
                };
                let f = |t: f64| one.jet(t).map(|o| (o.point - p).dot(j.way));
                if let (Some(fa), Some(fb)) = (f(*low), f(*high))
                    && (fa > 0.0) != (fb > 0.0)
                {
                    out.push([root(f, (*low, fa), (*high, fb)), s]);
                }
            }
        }
        out
    };
    out.extend(straight(a, b));
    out.extend(straight(b, a).into_iter().map(|[t, s]| [s, t]));
    // In different planes the directions are parallel only along the line of both.
    if let (Some(n), Some(m)) = (a.normal(), b.normal())
        && let Some(way) = n.cross(m).try_normalized()
        && n.cross(m).length() > SAME_WAY
    {
        for s in a.parallel(way) {
            out.extend(b.parallel(way).into_iter().map(|t| [s, t]));
        }
    }
    // Along one curve, with the places of the other that run the same way: the gap changes
    // sides along the common direction where it is square to that. The places of both stand
    // for it, so that neither runs far between two.
    let mut all = a.places();
    for t in b.places() {
        if let Some(j) = b.jet(t) {
            all.extend(a.parallel(j.way));
        }
    }
    all.sort_by(f64::total_cmp);
    all.dedup();
    if matches!(a, Carrier::Round(_)) {
        // Once round.
        let all_round: Vec<f64> = all
            .iter()
            .map(|t| t.rem_euclid(std::f64::consts::TAU))
            .collect();
        all = all_round;
        all.sort_by(f64::total_cmp);
        all.dedup();
        all.extend(all.first().map(|t| t + std::f64::consts::TAU));
    }
    let pair = |j: &Jet, t: f64| -> Option<Pair> {
        let k = b.jet(t)?;
        let gap = j.point - k.point;
        // How fast the gap along them changes with a step along the first.
        let bends = j.curvature.dot(k.curvature) / k.curvature.dot(k.curvature);
        let apart = gap.dot(j.curvature);
        Some(Pair {
            t,
            same: k.way.dot(j.way) > 0.0,
            along: gap.dot(j.way),
            turned: k.way.cross(j.way).length(),
            alike: (1.0 + apart - bends).abs() < 0.3 * (1.0 + apart.abs() + bends.abs()),
        })
    };
    let pairs = |s: f64| -> Vec<Pair> {
        let Some(j) = a.jet(s) else {
            return Vec::new();
        };
        b.parallel(j.way)
            .into_iter()
            .filter_map(|t| pair(&j, t))
            .collect()
    };
    let closed = matches!(b, Carrier::Round(_));
    let gap = |t: f64, u: f64| {
        let d = (t - u).abs();
        if closed {
            let d = d.rem_euclid(std::f64::consts::TAU);
            d.min(std::f64::consts::TAU - d)
        } else {
            d
        }
    };
    let same = |list: &[Pair], of: &Pair| -> Option<Pair> {
        list.iter()
            .filter(|p| p.same == of.same)
            .min_by(|p, q| gap(p.t, of.t).total_cmp(&gap(q.t, of.t)))
            .copied()
    };
    let mut rows: Vec<(f64, Vec<Pair>)> = all.into_iter().map(|s| (s, pairs(s))).collect();
    // Where the two bend nearly alike the gap hardly changes along them, and there may be
    // several pairs close to each other: the places stand closer there.
    let closest = match a {
        Carrier::Other(c) => (c.high - c.low) * 5e-4,
        _ => 2e-3,
    };
    let alike = |row: &[Pair]| row.iter().any(|p| p.alike);
    for _ in 0..8 {
        let mut more = Vec::with_capacity(rows.len());
        for (i, row) in rows.iter().enumerate() {
            more.push(row.clone());
            if let Some(next) = rows.get(i + 1)
                && next.0 - row.0 > closest
                && (alike(&row.1) || alike(&next.1))
            {
                let s = f64::midpoint(row.0, next.0);
                more.push((s, pairs(s)));
            }
        }
        if more.len() == rows.len() {
            break;
        }
        rows = more;
    }
    let flat = a.normal().is_some() && b.normal().is_some();
    for (i, (s, row)) in rows.iter().enumerate() {
        for own in row {
            let beside = |k: Option<usize>| {
                let (u, r) = rows.get(k?)?;
                let other = same(r, own)?;
                (same(row, &other)?.t == own.t).then_some((*u, other))
            };
            let (last, next) = (beside(i.checked_sub(1)), beside(Some(i + 1)));
            // The same pair at another place of the first curve.
            let at = |x: f64| {
                let j = a.jet(x)?;
                pair(&j, b.parallel_near(j.way, own.t)?)
            };
            let passes = |p: &Option<(f64, Pair)>| {
                p.is_some_and(|(_, p)| (p.along > 0.0) != (own.along > 0.0))
            };
            if own.along == 0.0 {
                out.push([*s, own.t]);
            } else if let Some((u, other)) = &next
                && passes(&next)
            {
                let x = root(
                    |x| at(x).map(|p| p.along),
                    (*s, own.along),
                    (*u, other.along),
                );
                out.extend(at(x).map(|p| [x, p.t]));
            }
            // Reached without being passed; and out of one plane, where the directions come
            // nearest to each other.
            let low = |value: fn(&Pair) -> f64| {
                last.is_none_or(|(_, p)| value(own) < value(&p))
                    && next.is_none_or(|(_, p)| value(own) <= value(&p))
            };
            let (from, to) = (last.map_or(*s, |l| l.0), next.map_or(*s, |n| n.0));
            let least = |value: fn(&Pair) -> f64| {
                let x = least_between(|x| at(x).map_or(f64::INFINITY, |p| value(&p)), from, to);
                at(x).map(|p| [x, p.t])
            };
            if low(|p| p.along.abs()) {
                out.push([*s, own.t]);
                if own.alike && !passes(&next) && !passes(&last) {
                    out.extend(least(|p| p.along.abs()));
                }
            }
            if !flat && low(|p| p.turned) {
                out.extend(least(|p| p.turned));
            }
        }
    }
    out
}

/// The pair of places near `places` with parallel directions and the gap square to them, by
/// Newton steps in lengths along the curves; `None` when they do not come to one.
fn settled(a: &Carrier, b: &Carrier, mut places: [f64; 2]) -> Option<[f64; 2]> {
    let mut last = f64::INFINITY;
    for _ in 0..30 {
        let (p, q) = (a.jet(places[0])?, b.jet(places[1])?);
        let gap = p.point - q.point;
        let along = gap.dot(p.way);
        let turned = p.way.cross(q.way);
        let bend = p.curvature.length() + q.curvature.length();
        if bend == 0.0 {
            return None;
        }
        // An angle counts as the length over which the curves turn by it.
        let scale = 1.0 / bend;
        let error = along.hypot(turned.length() * scale);
        // To the last digits of the places.
        let room = (p.point - Point3::ORIGIN).length() + (q.point - Point3::ORIGIN).length();
        if error <= 4.0 * f64::EPSILON * (room + scale) {
            return Some(places);
        }
        if error >= last {
            // No nearer: that is as far as the digits go, if it is near at all.
            return (error <= 1e-9 * (room + scale)).then_some(places);
        }
        last = error;
        // The rates of the two conditions with a step along each curve.
        let (u0, u) = (1.0 + gap.dot(p.curvature), p.curvature.cross(q.way) * scale);
        let (v0, v) = (-q.way.dot(p.way), p.way.cross(q.curvature) * scale);
        let uu = u0 * u0 + u.dot(u);
        let uv = u0 * v0 + u.dot(v);
        let vv = v0 * v0 + v.dot(v);
        let turned = turned * scale;
        let (ur, vr) = (-(u0 * along + u.dot(turned)), -(v0 * along + v.dot(turned)));
        let det = uu * vv - uv * uv;
        if det <= 1e-24 * uu * vv {
            return None;
        }
        places[0] += (ur * vv - vr * uv) / det / p.speed;
        places[1] += (vr * uu - ur * uv) / det / q.speed;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::GeometricConstraint;
    use crate::entity::{CurveKind, EntityId, SketchLine};
    use crate::sketch::{PointArg, Sketch, conic_nurbs, scale_about_point, transform_curve};
    use cw_geom::{Arc3D, Circle3D, Ellipse3D, EllipticalArc3D};
    use cw_math::Matrix4;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    /// A curve of every kind that passes the origin along X, away from its ends, each bent
    /// another way there.
    fn kinds() -> Vec<(CurveKind, CurveGeometry)> {
        let (x, z) = (Vector3::X, Vector3::Z);
        let pi = std::f64::consts::PI;
        let even = vec![
            p(-3., 2.),
            p(-1.5, -0.3),
            p(0., 0.4),
            p(1.5, -0.3),
            p(3., 2.),
        ];
        let knots = vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.];
        let all = vec![
            (
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(p(-2., 0.), p(3., 0.))),
            ),
            (
                CurveKind::Circle,
                CurveGeometry::Circle(Circle3D::create_proper(p(0., 1.), z, 1.).unwrap()),
            ),
            (
                CurveKind::Arc,
                CurveGeometry::Arc(
                    Arc3D::create_proper(p(0., 2.2), z, x, 2.2, 1.2 * pi, 1.9 * pi).unwrap(),
                ),
            ),
            (
                CurveKind::Ellipse,
                CurveGeometry::Ellipse(
                    Ellipse3D::create_proper(p(0., 0.8), z, x, 1.7, 0.8).unwrap(),
                ),
            ),
            (
                CurveKind::EllipticalArc,
                CurveGeometry::EllipticalArc(
                    EllipticalArc3D::create_proper(p(0., 0.6), z, x, 2.5, 0.6, 1.2 * pi, 1.9 * pi)
                        .unwrap(),
                ),
            ),
            (
                CurveKind::Conic,
                CurveGeometry::Conic {
                    nurbs: conic_nurbs(p(-1., 0.5), p(0., -0.5), p(1., 0.5), 0.5),
                    rho: 0.5,
                    control_points: vec![p(-1., 0.5), p(0., -0.5), p(1., 0.5)],
                },
            ),
            (
                CurveKind::ControlPointSpline,
                CurveGeometry::ControlPointSpline {
                    degree: 3,
                    control_points: even.clone(),
                    knots: knots.clone(),
                },
            ),
            (
                CurveKind::FittedSpline,
                CurveGeometry::FittedSpline {
                    degree: 5,
                    fit_points: vec![p(-2., 1.), p(-1., 0.3), p(0., 0.), p(1., 0.3), p(2., 1.)],
                    conditions: Vec::new(),
                    curve: None,
                },
            ),
            (
                CurveKind::FixedSpline,
                CurveGeometry::FixedSpline {
                    degree: 3,
                    control_points: even.iter().map(|q| p(q.x * 0.7, q.y * 1.3)).collect(),
                    knots,
                    weights: None,
                    fit_points: Vec::new(),
                },
            ),
        ];
        // The middle of a spline is brought to the origin: each is even about the Y axis.
        all.into_iter()
            .map(|(kind, g)| {
                let Some(Carrier::Other(c)) = Carrier::of(&g) else {
                    return (kind, g);
                };
                let middle = c.curve.evaluate((c.low + c.high) / 2.0, 1).unwrap();
                assert!(middle.point.x.abs() < 1e-9 && middle.d1.y.abs() < 1e-9);
                let down = Matrix4::from_translation(Vector3::new(0., -middle.point.y, 0.));
                (kind, transform_curve(&g, &down).unwrap())
            })
            .collect()
    }

    fn turned(g: &CurveGeometry, degrees: f64, axis: Vector3) -> CurveGeometry {
        let m = Matrix4::rotation(degrees.to_radians(), axis, p(0., 0.));
        transform_curve(g, &m).unwrap()
    }

    /// A sketch with the two curves, both fixed, and a tangency asked of them.
    fn asked(
        a: &(CurveKind, CurveGeometry),
        b: &(CurveKind, CurveGeometry),
    ) -> (Sketch, bool, bool) {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let ids: Vec<EntityId> = [a, b]
            .map(|(kind, g)| s.push_curve(*kind, g.clone(), Vec::new()))
            .to_vec();
        for id in &ids {
            s.set_is_fixed(*id, true).unwrap();
        }
        let before = format!("{:?}", s.iter().collect::<Vec<_>>());
        let taken = s.add_tangent(Some(ids[0]), Some(ids[1])).is_ok();
        let same = format!("{:?}", s.iter().collect::<Vec<_>>()) == before;
        (s, taken, same)
    }

    fn course(g: &CurveGeometry) -> Carrier {
        Carrier::of(g).unwrap()
    }

    #[test]
    fn every_pair_of_kinds_touches_along_one_direction_and_not_across() {
        let all = kinds();
        for (i, a) in all.iter().enumerate() {
            for (k, b) in all[i..].iter().enumerate() {
                if a.0 == CurveKind::Line && b.0 == CurveKind::Line {
                    continue;
                }
                let name = format!("{:?} and {:?}", a.0, b.0);
                // Along X in one plane, bent the other way, in another plane, and there
                // again turned about together.
                for (tilt, about) in [(180., 0.), (35., 0.), (-110., 50.)] {
                    let other = (b.0, turned(&b.1, tilt, Vector3::X));
                    let [one, two] = [a.clone(), other]
                        .map(|(k, g)| (k, turned(&g, about, Vector3::new(1., 2., 0.5))));
                    let (p, q) = (course(&one.1), course(&two.1));
                    assert!(touch(&p, &q) && touch(&q, &p), "{name}, {tilt}");
                    // As a constraint of a sketch, for some of them.
                    if k == 1 {
                        let (s, taken, same) = asked(&one, &two);
                        assert!(taken && same, "{name}, {tilt}: {:?}", s.constraints());
                    }
                }
                // Through the same point across it, in one plane and out of it.
                for (turn, axis) in [(40., Vector3::Z), (65., Vector3::new(0., 1., 0.4))] {
                    let other = (b.0, turned(&b.1, turn, axis));
                    let (p, q) = (course(&a.1), course(&other.1));
                    assert!(!touch(&p, &q) && !touch(&q, &p), "{name} across, {turn}");
                    if k == 1 {
                        let (s, taken, same) = asked(&other, a);
                        assert!(
                            !taken && same && s.constraints().is_empty(),
                            "{name} across"
                        );
                    }
                }
            }
        }
    }

    /// The curves of every kind with the X axis drawn out by `x` and the Y axis by `y`; what
    /// has to stay round by `x` alone.
    fn drawn_out(x: f64, y: f64) -> Vec<(CurveKind, CurveGeometry)> {
        let out = |q: &Point3| p(q.x * x, q.y * y);
        let all = |list: &[Point3]| list.iter().map(out).collect::<Vec<_>>();
        let (u, n) = (Vector3::X, Vector3::Z);
        // The longer half axis comes first.
        let axes = |a: f64, b: f64| {
            if a >= b {
                (u, a, b)
            } else {
                (Vector3::Y, b, a)
            }
        };
        kinds()
            .into_iter()
            .map(|(kind, g)| {
                let g = match &g {
                    CurveGeometry::Line(l) => {
                        CurveGeometry::Line(SketchLine::new(out(&l.start()), out(&l.end())))
                    }
                    CurveGeometry::Ellipse(_) => {
                        let (way, a, b) = axes(1.7 * x, 0.8 * y);
                        let c = p(0., 0.8 * y);
                        CurveGeometry::Ellipse(Ellipse3D::create_proper(c, n, way, a, b).unwrap())
                    }
                    CurveGeometry::EllipticalArc(_) => {
                        let (way, a, b) = axes(2.5 * x, 0.6 * y);
                        let c = p(0., 0.6 * y);
                        let arc = EllipticalArc3D::create_proper(c, n, way, a, b, 0.1, 6.);
                        CurveGeometry::EllipticalArc(arc.unwrap())
                    }
                    CurveGeometry::Conic { control_points, .. } => {
                        let c = all(control_points);
                        CurveGeometry::Conic {
                            nurbs: conic_nurbs(c[0], c[1], c[2], 0.5),
                            rho: 0.5,
                            control_points: c,
                        }
                    }
                    CurveGeometry::ControlPointSpline {
                        degree,
                        control_points,
                        knots,
                    } => CurveGeometry::ControlPointSpline {
                        degree: *degree,
                        control_points: all(control_points),
                        knots: knots.clone(),
                    },
                    // The curve it gives: fitted anew after a turn it would come out another
                    // one, by more than the tolerance at the largest size.
                    CurveGeometry::FittedSpline { fit_points, .. } => {
                        let c = crate::spline_fit::fitted_curve(&all(fit_points)).unwrap();
                        CurveGeometry::FixedSpline {
                            degree: 5,
                            control_points: c.control_points(),
                            knots: c.knots().to_vec(),
                            weights: None,
                            fit_points: Vec::new(),
                        }
                    }
                    CurveGeometry::FixedSpline {
                        degree,
                        control_points,
                        knots,
                        ..
                    } => CurveGeometry::FixedSpline {
                        degree: *degree,
                        control_points: all(control_points),
                        knots: knots.clone(),
                        weights: None,
                        fit_points: Vec::new(),
                    },
                    round => {
                        let c = Carrier::of(round).unwrap();
                        let Carrier::Round(c) = c else { panic!() };
                        transform_curve(round, &scale_about_point(c.centre, x)).unwrap()
                    }
                };
                (kind, g)
            })
            .collect()
    }

    /// A parameter part of the way along a curve.
    fn part(c: &Carrier, share: f64) -> f64 {
        match c {
            Carrier::Line(..) => 0.3,
            Carrier::Round(_) => std::f64::consts::TAU * share,
            Carrier::Other(o) => o.low + (o.high - o.low) * share,
        }
    }

    #[test]
    fn curves_of_any_size_and_shape_touch_where_they_are_laid_together() {
        let shapes = [(1., 1.), (100., 0.5), (1., 1e-4), (1e-3, 0.2)];
        let mut checked = 0;
        for size in [1e-3, 1., 1e4] {
            for (k, (x, y)) in shapes.into_iter().enumerate() {
                let all = drawn_out(x * size, y * size);
                for (i, (one, a)) in all.iter().enumerate() {
                    for (j, (two, b)) in all.iter().enumerate().skip(i) {
                        if *one == CurveKind::Line && *two == CurveKind::Line {
                            continue;
                        }
                        // A place on each, and the second laid along the first there.
                        #[allow(clippy::cast_precision_loss)]
                        let share = |n: usize| 0.07 + 0.83 * ((n * 7) % 19) as f64 / 18.0;
                        let (c, d) = (course(a), course(b));
                        let (o, r) = (
                            c.jet(part(&c, share(i + k))).unwrap(),
                            d.jet(part(&d, share(j + 3 * k + 5))).unwrap(),
                        );
                        let way = |w: Vector3| w.y.atan2(w.x);
                        // A curve on itself touches nowhere: that one goes outside.
                        let back = if i == j { std::f64::consts::PI } else { 0. };
                        let angle = way(o.way) - way(r.way) + back;
                        let turn = Matrix4::rotation(angle, Vector3::Z, r.point);
                        let lay = Matrix4::from_translation(o.point - r.point) * turn;
                        let b = transform_curve(b, &lay).unwrap();
                        let name = format!("{one:?} and {two:?}, {size} x ({x}, {y})");
                        let d = course(&b);
                        let least = near_touches(&c, &d)
                            .first()
                            .map(|places| error_at(&c, &d, *places).unwrap().map(|v| v.length()));
                        let on = d.jet(part(&d, share(j + 3 * k + 5))).unwrap();
                        let laid = [on.point.distance_to(o.point), on.way.cross(o.way).length()];
                        assert!(touch(&c, &d), "{name}: {least:?}, laid to {laid:?}");
                        // Lifted off along the common normal: the pair of places is still
                        // found, with just that gap.
                        let up = Vector3::Z.cross(o.way) * (1e-3 * size * y.min(x));
                        let b = transform_curve(&b, &Matrix4::from_translation(up)).unwrap();
                        let d = course(&b);
                        let found = near_touches(&c, &d).into_iter().any(|places| {
                            let [gap, turn] = error_at(&c, &d, places).unwrap();
                            (gap + up).length() <= 1e-9 * size.max(1.0) * x.max(y)
                                && turn.length() <= 1e-9
                        });
                        assert!(found, "{name}, apart");
                        checked += 1;
                    }
                }
            }
        }
        assert_eq!(checked, 3 * 4 * 44);
    }

    #[test]
    fn both_parallel_tangents_of_a_round_curve_are_found_at_any_shape() {
        for (a, b) in [
            (1., 1.),
            (100., 1.),
            (1e4, 1e-2),
            (1e-2, 1e-4),
            (3e4, 2e4),
            (1e3, 1e-4),
        ] {
            let e = Ellipse3D::create_proper(p(0., 0.), Vector3::Z, Vector3::X, a, b).unwrap();
            let round = course(&CurveGeometry::Ellipse(e));
            for degrees in [0_f64, 0.01, 0.43, 7., 45., 89.9, 90., 133.] {
                let (sin, cos) = degrees.to_radians().sin_cos();
                let way = Vector3::new(cos, sin, 0.);
                // The distance of the two from the centre.
                let out = Vector3::new(-sin, cos, 0.);
                let far = (a * sin).hypot(b * cos);
                for side in [1., -1.] {
                    let line = Carrier::Line(p(0., 0.) + out * (far * side), way);
                    assert!(touch(&round, &line), "{a} x {b} at {degrees}");
                    assert!(touch(&line, &round));
                }
                let middle = Carrier::Line(p(0., 0.), way);
                let gaps: Vec<f64> = near_touches(&round, &middle)
                    .into_iter()
                    .map(|places| error_at(&round, &middle, places).unwrap()[0].dot(out))
                    .collect();
                assert_eq!(gaps.len(), 2, "{a} x {b} at {degrees}: {gaps:?}");
                for side in [1., -1.] {
                    let off = |g: &f64| (g - far * side).abs();
                    assert!(gaps.iter().any(|g| off(g) <= 1e-12 * a), "{gaps:?}");
                }
            }
        }
    }

    #[test]
    fn a_sliding_line_touches_a_long_narrow_ellipse_on_either_side() {
        // Along (20, 1.1) to (100, 0.5) it touches at (60, 0.8).
        for down in [0., 0.4, -2.9] {
            let mut s = Sketch::new("s", Matrix4::IDENTITY);
            let e = s
                .add_ellipse(PointArg::Raw(p(0., 0.)), p(100., 0.), p(0., 1.))
                .unwrap();
            s.set_is_fixed(e, true).unwrap();
            let mut line = |a: Point3, b: Point3| {
                s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
                    .unwrap()
            };
            let guide = line(p(20., 9.1), p(100., 8.5));
            let l = line(p(20., 1.1 + down), p(100., 0.5 + down));
            s.set_is_fixed(guide, true).unwrap();
            s.add_parallel(Some(guide), Some(l)).unwrap();
            s.add_tangent(Some(l), Some(e)).unwrap();
            let Some(crate::entity::SketchEntity::Curve(c)) = s.entity_by_id(l) else {
                panic!("a line")
            };
            let CurveGeometry::Line(g) = &c.curve else {
                panic!("a line")
            };
            // At the height it has over the centre, 1.25 or as far below.
            let (a, d) = (g.start(), g.direction());
            let height = a.y - a.x * d.y / d.x;
            assert!((d.y / d.x + 0.0075).abs() < 1e-12);
            assert!((height.abs() - 1.25).abs() < 1e-9, "{height}");
            assert_eq!(height > 0., down > -1.);
        }
    }

    #[test]
    fn an_arc_across_an_ellipse_in_space_is_refused() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let e = s
            .add_ellipse(PointArg::Raw(p(-2., 0.)), p(0., 0.), p(-2., 1.))
            .unwrap();
        let arc = s
            .add_three_point_arc(
                PointArg::Raw(Point3::new(1., 1., -2.)),
                p(0., 0.),
                PointArg::Raw(Point3::new(1., -2., 1.)),
            )
            .unwrap();
        for id in [e, arc] {
            s.set_is_fixed(id, true).unwrap();
        }
        let (held, count) = (s.positions(), s.constraints().len());
        assert!(s.add_tangent(Some(arc), Some(e)).is_err());
        assert!(s.add_tangent(Some(e), Some(arc)).is_err());
        assert_eq!((s.positions(), s.constraints().len()), (held, count));
    }

    #[test]
    fn equal_circles_on_each_other_come_to_touch() {
        for free_first in [true, false] {
            let mut s = Sketch::new("s", Matrix4::IDENTITY);
            let [a, b] = [(); 2].map(|()| {
                s.add_circle_by_center_radius(Some(PointArg::Raw(p(0., 0.))), 2.)
                    .unwrap()
            });
            s.set_is_fixed(a, true).unwrap();
            s.add_radial_dimension(b, p(3., 3.), true).unwrap();
            let (one, two) = if free_first { (b, a) } else { (a, b) };
            s.add_tangent(Some(one), Some(two)).unwrap();
            let round = |id| match s.entity_by_id(id) {
                Some(crate::entity::SketchEntity::Curve(c)) => Round::of(&c.curve).unwrap(),
                other => panic!("{other:?}"),
            };
            assert!(round(a).centre.distance_to(p(0., 0.)) < 1e-12);
            assert!((round(b).centre.distance_to(p(0., 0.)) - 4.).abs() < 1e-7);
            assert!((round(b).extent(Vector3::X) - 2.).abs() < 1e-9);
        }
    }

    #[test]
    fn a_free_line_comes_to_touch_a_fixed_curve_of_every_kind() {
        for (kind, g) in kinds().into_iter().skip(1) {
            for held in [0, 1] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let fixed = s.push_curve(kind, g.clone(), Vec::new());
                s.set_is_fixed(fixed, true).unwrap();
                let l = s
                    .add_line_by_two_points(
                        Some(PointArg::Raw(p(-3., -0.5))),
                        Some(PointArg::Raw(p(2., -0.7))),
                    )
                    .unwrap();
                let end = match s.entity_by_id(l) {
                    Some(crate::entity::SketchEntity::Curve(c)) => c.point_refs()[held],
                    other => panic!("{other:?}"),
                };
                s.set_is_fixed(end, true).unwrap();
                let c = GeometricConstraint::Tangent {
                    first: l,
                    second: fixed,
                };
                s.add_solved_constraint(c.clone())
                    .unwrap_or_else(|e| panic!("{kind:?}, end {held}: {e:?}"));
                assert!(s.holds_now(&c), "{kind:?}");
            }
        }
    }
}
