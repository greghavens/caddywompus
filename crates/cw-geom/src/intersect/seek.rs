//! A search of one surface for every closed curve in which another meets it.
//!
//! The surface is taken as rational Bézier patches: a spline span by span between its knots,
//! a sphere, torus, cylinder or cone by quarter turns. A patch lies in the hull of its
//! control points, so one whose hull does not meet the other surface holds no intersection.
//! Any other is halved until its normals and the other surface's can nowhere be parallel. A
//! closed curve of the intersection has a point inside it where they are, the farthest from
//! the other surface, so none closes within such a patch: the halving goes on round that
//! point until the patches about it lie to either side of the surface. The sides of every
//! patch the halving ends at are settled the same way: each is halved until its hull is clear
//! of the other surface or it runs towards or away from it all along, when its two ends tell
//! whether it crosses. So a curve that only comes over a fold between two patches, and leaves
//! by the side it came in, is found as well.
//!
//! The search says so when it runs out of room: a curve is never missed in silence.

use std::f64::consts::FRAC_1_SQRT_2;

use cw_math::{BoundingBox3, Interval, Point3, Vector3};
use cw_nurbs::NurbsSurface;

use crate::error::GeomError;
use crate::surface::Surface;
use crate::surface::ruled::RuledCore;

/// The most patches looked at.
const MOST_PATCHES: usize = 400_000;
/// Within this distance (cm) of the other surface throughout, a patch only touches it.
const TOUCH: f64 = 1e-6;

const UNRESOLVED: GeomError =
    GeomError::InternalValidation("the intersection of two surfaces could not be resolved");

/// A rational Bézier patch: control points `(x·w, y·w, z·w, w)`, `v` running fastest.
#[derive(Clone, Debug)]
struct Patch {
    rows: usize,
    cols: usize,
    net: Vec<[f64; 4]>,
}

fn blend(a: [f64; 4], b: [f64; 4], t: f64) -> [f64; 4] {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t)
}

fn place(h: [f64; 4]) -> Point3 {
    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
}

/// The two halves of a Bézier curve's control points.
fn halves(line: &[[f64; 4]]) -> (Vec<[f64; 4]>, Vec<[f64; 4]>) {
    let mut work = line.to_vec();
    let (mut low, mut high) = (vec![work[0]], vec![work[work.len() - 1]]);
    while work.len() > 1 {
        work = work.windows(2).map(|w| blend(w[0], w[1], 0.5)).collect();
        low.push(work[0]);
        high.push(work[work.len() - 1]);
    }
    high.reverse();
    (low, high)
}

/// A cone of directions about a unit axis: the axis and the half angle.
type Fan = (Vector3, f64);

impl Patch {
    fn new(rows: usize, cols: usize, points: impl Iterator<Item = (Point3, f64)>) -> Self {
        Self {
            rows,
            cols,
            net: points
                .map(|(p, w)| [p.x * w, p.y * w, p.z * w, w])
                .collect(),
        }
    }

    fn points(&self) -> Vec<Point3> {
        self.net.iter().map(|&h| place(h)).collect()
    }

    fn split(&self, along_u: bool) -> [Patch; 2] {
        let (lines, n) = if along_u {
            (self.cols, self.rows)
        } else {
            (self.rows, self.cols)
        };
        let index = |line: usize, k: usize| {
            if along_u {
                k * self.cols + line
            } else {
                line * self.cols + k
            }
        };
        let mut out = [self.clone(), self.clone()];
        for line in 0..lines {
            let own: Vec<[f64; 4]> = (0..n).map(|k| self.net[index(line, k)]).collect();
            let (low, high) = halves(&own);
            for k in 0..n {
                out[0].net[index(line, k)] = low[k];
                out[1].net[index(line, k)] = high[k];
            }
        }
        out
    }

    /// The control points of the four sides, end to end round the patch.
    fn sides(&self) -> [Vec<[f64; 4]>; 4] {
        let at = |i: usize, j: usize| self.net[i * self.cols + j];
        let (r, c) = (self.rows - 1, self.cols - 1);
        [
            (0..=c).map(|j| at(0, j)).collect(),
            (0..=r).map(|i| at(i, c)).collect(),
            (0..=c).rev().map(|j| at(r, j)).collect(),
            (0..=r).rev().map(|i| at(i, 0)).collect(),
        ]
    }

    /// The directions of the derivative along one parameter: those of the control polygon's
    /// steps, widened by how unequal the weights are.
    fn steps(&self, along_u: bool, size: f64) -> Option<Fan> {
        let mut steps = Vec::new();
        for i in 0..self.rows {
            for j in 0..self.cols {
                let (k, l) = if along_u { (i + 1, j) } else { (i, j + 1) };
                if k >= self.rows || l >= self.cols {
                    continue;
                }
                let (a, b) = (self.net[i * self.cols + j], self.net[k * self.cols + l]);
                let slack = ((b[3] - a[3]) / b[3]).abs() * size;
                steps.push((place(b) - place(a), slack));
            }
        }
        let sum = steps
            .iter()
            .fold(Vector3::new(0.0, 0.0, 0.0), |s, d| s + d.0);
        let axis = sum.try_normalized()?;
        // Every step lies in a cone about the axis; the sum of cones is the cone.
        let mut widest: f64 = 0.0;
        for (d, slack) in steps {
            let along = d.dot(axis) - slack;
            let across = (d - axis * d.dot(axis)).length() + slack;
            if across <= 1e-14 * size && along >= -1e-14 * size {
                continue; // a side drawn together to a point
            }
            if along <= 0.0 {
                return None;
            }
            widest = widest.max(across.atan2(along));
        }
        Some((axis, widest))
    }

    /// The directions of the patch's normal.
    fn normals(&self, size: f64) -> Option<Fan> {
        let ((a, x), (b, y)) = (self.steps(true, size)?, self.steps(false, size)?);
        let n = a.cross(b);
        let sine = (x + y + x * y) / n.length();
        (sine < 1.0).then(|| (n.normalized(), sine.asin()))
    }
}

/// The patches of a spline, span by span between its knots.
fn spline_patches(
    s: &NurbsSurface,
    keep: &dyn Fn(&[Point3]) -> bool,
) -> Result<Vec<Patch>, GeomError> {
    let spans = |knots: &[f64], r: Interval| -> Vec<(f64, f64)> {
        let mut at: Vec<f64> = knots
            .iter()
            .copied()
            .filter(|&k| k > r.start && k < r.end)
            .collect();
        at.push(r.start);
        at.push(r.end);
        at.sort_by(f64::total_cmp);
        at.windows(2)
            .filter(|w| w[1] - w[0] > 1e-12 * r.length())
            .map(|w| (w[0], w[1]))
            .collect()
    };
    let us = spans(s.evaluation_knots_u(), s.u_range());
    let vs = spans(s.evaluation_knots_v(), s.v_range());
    let (v0, v1) = (s.v_range().start, s.v_range().end);
    let mut out = Vec::new();
    for (a, b) in us {
        let strip = s.extract(a, b, v0, v1).map_err(|_| UNRESOLVED)?;
        if strip.weights().is_some_and(|w| w.iter().any(|w| *w <= 0.0)) {
            return Err(UNRESOLVED);
        }
        if !keep(strip.control_points()) {
            continue;
        }
        for &(c, d) in &vs {
            let own = strip.extract(a, b, c, d).map_err(|_| UNRESOLVED)?;
            let (rows, cols) = (own.degree_u() + 1, own.degree_v() + 1);
            if own.control_point_count_u() != rows || own.control_point_count_v() != cols {
                return Err(UNRESOLVED);
            }
            let weights = own.weights();
            let net = (0..rows)
                .flat_map(|i| (0..cols).map(move |j| (i, j)))
                .map(|(i, j)| {
                    (
                        own.control_point(i, j),
                        weights.map_or(1.0, |w| w[i * cols + j]),
                    )
                });
            out.push(Patch::new(rows, cols, net));
        }
    }
    Ok(out)
}

/// The quarter turns of a circle: control points in units of the radius, with weights.
const QUARTERS: [[(f64, f64, f64); 3]; 4] = {
    const W: f64 = FRAC_1_SQRT_2;
    [
        [(1.0, 0.0, 1.0), (1.0, 1.0, W), (0.0, 1.0, 1.0)],
        [(0.0, 1.0, 1.0), (-1.0, 1.0, W), (-1.0, 0.0, 1.0)],
        [(-1.0, 0.0, 1.0), (-1.0, -1.0, W), (0.0, -1.0, 1.0)],
        [(0.0, -1.0, 1.0), (1.0, -1.0, W), (1.0, 0.0, 1.0)],
    ]
};

/// A surface swept round an axis by quarters: `profile` gives `(radius, height, weight)`.
fn swept(
    o: Point3,
    x: Vector3,
    y: Vector3,
    z: Vector3,
    profiles: &[Vec<(f64, f64, f64)>],
) -> Vec<Patch> {
    let mut out = Vec::new();
    for q in &QUARTERS {
        for p in profiles {
            let net = q.iter().flat_map(|&(cx, cy, w)| {
                p.iter()
                    .map(move |&(r, h, v)| (o + (x * cx + y * cy) * r + z * h, w * v))
            });
            out.push(Patch::new(3, p.len(), net));
        }
    }
    out
}

fn patches(
    g: &Surface,
    core: Option<&RuledCore>,
    span: Option<Interval>,
    keep: &dyn Fn(&[Point3]) -> bool,
) -> Result<Vec<Patch>, GeomError> {
    let arc = |q: &[(f64, f64, f64); 3], major: f64, r: f64| -> Vec<(f64, f64, f64)> {
        q.iter()
            .map(|&(a, b, w)| (major + r * a, r * b, w))
            .collect()
    };
    Ok(match g {
        Surface::Nurbs(s) => spline_patches(s, keep)?,
        Surface::Sphere(s) => swept(
            s.origin(),
            Vector3::X,
            Vector3::Y,
            Vector3::Z,
            &[
                arc(&QUARTERS[3], 0.0, s.radius()),
                arc(&QUARTERS[0], 0.0, s.radius()),
            ],
        ),
        Surface::Torus(t) => {
            let z = t.axis().normalized();
            let x = z.arbitrary_perpendicular().normalized();
            let turns: Vec<_> = QUARTERS
                .iter()
                .map(|q| arc(q, t.major_radius(), t.minor_radius()))
                .collect();
            swept(t.origin(), x, z.cross(x), z, &turns)
        }
        _ => {
            // A cylinder or cone over the heights the region spans.
            let (Some(c), Some(u)) = (core, span) else {
                return Err(UNRESOLVED);
            };
            let scale = c.a * c.cos_h.abs();
            let ends = [u.start * scale, u.end * scale]
                .map(|z| (1.0 + c.ka * z / c.a, z, 1.0))
                .to_vec();
            let f = &c.frame;
            swept(f.origin, f.x * c.a, f.y * c.b, f.z, &[ends])
        }
    })
}

/// The other surface, as the tests against a hull need it.
enum Other<'a> {
    Plane(Point3, Vector3),
    Sphere(Point3, f64),
    Ruled(&'a RuledCore),
    Torus(Point3, Vector3, f64, f64),
    Spline,
}

/// The hull of some control points: a ball round it.
struct Ball {
    c: Point3,
    r: f64,
}

impl Ball {
    fn of(points: &[Point3]) -> Self {
        let b = BoundingBox3::from_points(points).unwrap_or(BoundingBox3::EMPTY);
        let c = b.center();
        let r = points.iter().map(|p| p.distance_to(c)).fold(0.0, f64::max);
        Self { c, r }
    }
}

impl Other<'_> {
    /// A function negative on one side of the surface and positive on the other, no larger
    /// than the distance where the surface is round.
    fn value(&self, p: Point3) -> f64 {
        match self {
            Other::Plane(o, n) => (p - *o).dot(*n),
            Other::Sphere(o, r) => p.distance_to(*o) - r,
            Other::Ruled(c) => {
                let l = c.frame.local_point(p);
                c.a * ((l.x / c.a).hypot(l.y / c.b) - 1.0) - c.ka * l.z
            }
            Other::Torus(o, z, major, minor) => {
                let w = p - *o;
                let h = w.dot(*z);
                ((w - *z * h).length() - major).hypot(h) - minor
            }
            Other::Spline => 0.0,
        }
    }

    fn gradient(&self, p: Point3) -> Option<Vector3> {
        match self {
            Other::Plane(_, n) => Some(*n),
            Other::Sphere(o, _) => (p - *o).try_normalized(),
            Other::Ruled(c) => {
                let l = c.frame.local_point(p);
                let rho = (l.x / c.a).hypot(l.y / c.b);
                (rho > 1e-12).then(|| {
                    let g = Vector3::new(l.x / (c.a * rho), l.y * c.a / (c.b * c.b * rho), -c.ka);
                    c.frame.vector_to_world(g)
                })
            }
            Other::Torus(o, z, major, _) => {
                let w = p - *o;
                let h = w.dot(*z);
                let r = w - *z * h;
                let ring = r.try_normalized()? * *major;
                (w - ring).try_normalized()
            }
            Other::Spline => None,
        }
    }

    /// Whether the hull of `points` cannot meet the surface.
    fn clear_of(&self, points: &[Point3], ball: &Ball) -> bool {
        let inside = || points.iter().all(|&p| self.value(p) < 0.0);
        // What the function is at least over the hull, from its slope at the middle, when
        // it bends down no faster than `bend`.
        let above = |bend: f64| {
            let f = self.value(ball.c);
            self.gradient(ball.c).is_some_and(|g| {
                let drop = 0.5 * bend * ball.r * ball.r;
                points.iter().all(|&p| f + g.dot(p - ball.c) - drop > 0.0)
            })
        };
        match self {
            Other::Plane(..) => inside() || points.iter().all(|&p| self.value(p) > 0.0),
            // Convex functions: greatest at a control point, above every slope.
            Other::Sphere(..) | Other::Ruled(_) => inside() || above(0.0),
            Other::Torus(o, z, major, _) => {
                let w = ball.c - *o;
                let h = w.dot(*z);
                let rho = (w - *z * h).length();
                let from_axis = rho - ball.r;
                let from_ring = (rho - major).hypot(h) - ball.r;
                let f = self.value(ball.c);
                if f.abs() > ball.r {
                    return true;
                }
                if f > 0.0 {
                    return from_axis > 0.0 && above(1.0 / from_axis);
                }
                from_axis > 0.0
                    && from_ring > 0.0
                    && self.gradient(ball.c).is_some_and(|g| {
                        let rise = 0.5 * ball.r * ball.r * (1.0 / from_ring + 1.0 / from_axis);
                        points.iter().all(|&p| f + g.dot(p - ball.c) + rise < 0.0)
                    })
            }
            Other::Spline => false,
        }
    }

    /// The directions of the surface's normal near a hull.
    fn normals(&self, ball: &Ball) -> Option<Fan> {
        let turn = |r: f64, from: f64| (r < from).then(|| (r / from).asin());
        let angle = match self {
            Other::Plane(..) => 0.0,
            Other::Sphere(o, _) => turn(ball.r, ball.c.distance_to(*o))?,
            Other::Ruled(c) => {
                let l = c.frame.local_point(ball.c);
                let (small, large) = (c.a.min(c.b), c.a.max(c.b));
                // The angle about the axis on the round section, stretched back.
                turn(ball.r / small, (l.x / c.a).hypot(l.y / c.b))? * (large / small)
            }
            Other::Torus(o, z, major, _) => {
                let w = ball.c - *o;
                let h = w.dot(*z);
                let rho = (w - *z * h).length();
                turn(ball.r, rho)? + turn(ball.r, (rho - major).hypot(h))?
            }
            Other::Spline => return None,
        };
        Some((self.gradient(ball.c)?.try_normalized()?, angle))
    }
}

/// Whether no direction of one fan is parallel to one of the other.
fn never_parallel(a: Fan, b: Fan) -> bool {
    a.0.dot(b.0).abs().min(1.0).acos() > a.1 + b.1 + 1e-9
}

/// Whether a plane parts two sets of points, across one of the likely directions.
fn parted(a: &[Point3], b: &[Point3], likely: &[Vector3]) -> bool {
    likely.iter().any(|&d| {
        let reach = |s: &[Point3]| {
            s.iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                    let h = p.as_vector().dot(d);
                    (lo.min(h), hi.max(h))
                })
        };
        let ((a0, a1), (b0, b1)) = (reach(a), reach(b));
        a1 < b0 || b1 < a0
    })
}

/// A patch of the other spline with what the tests need of it.
#[derive(Clone)]
struct Facing {
    patch: std::rc::Rc<Patch>,
    points: std::rc::Rc<Vec<Point3>>,
    r: f64,
    fan: Option<Fan>,
}

impl Facing {
    fn of(patch: Patch) -> Self {
        let points = patch.points();
        let ball = Ball::of(&points);
        Self {
            fan: patch.normals(2.0 * ball.r),
            patch: std::rc::Rc::new(patch),
            points: std::rc::Rc::new(points),
            r: ball.r,
        }
    }
}

/// Points of the intersection of `g` and `f` in the region, one at least on every closed
/// curve of it inside `g`; `span` is the part of `g`'s first parameter the region spans.
///
/// # Errors
/// [`GeomError::InternalValidation`] when the search runs out of room, or a spline cannot be
/// taken apart.
pub(super) fn closed_curve_seeds(
    g: &Surface,
    f: &Surface,
    cores: [Option<&RuledCore>; 2],
    span: Option<Interval>,
    region: &BoundingBox3,
) -> Result<Vec<Point3>, GeomError> {
    let near =
        |points: &[Point3]| BoundingBox3::from_points(points).is_some_and(|b| b.intersects(region));
    let other = match (f, cores[1]) {
        (Surface::Plane(p), _) => Other::Plane(p.origin(), p.unit_normal()),
        (Surface::Sphere(s), _) => Other::Sphere(s.origin(), s.radius()),
        (Surface::Torus(t), _) => Other::Torus(
            t.origin(),
            t.axis().normalized(),
            t.major_radius(),
            t.minor_radius(),
        ),
        (_, Some(c)) => Other::Ruled(c),
        _ => Other::Spline,
    };
    let facing: Vec<Facing> = if let (Other::Spline, Surface::Nurbs(s)) = (&other, f) {
        spline_patches(s, &near)?
            .into_iter()
            .map(Facing::of)
            .filter(|q| near(&q.points))
            .collect()
    } else {
        Vec::new()
    };
    let splines = matches!(other, Other::Spline);
    let side = |p: Point3| -> Option<f64> {
        let o = f.offset_of(p)?;
        (o.beyond <= TOUCH).then_some(o.distance)
    };
    let mut seeds = Vec::new();
    let mut left: Vec<(Patch, Vec<Facing>)> = patches(g, cores[0], span, &near)?
        .into_iter()
        .map(|p| (p, facing.clone()))
        .collect();
    let mut seen: usize = 0;
    while let Some((patch, mut facing)) = left.pop() {
        seen += 1;
        if seen > MOST_PATCHES {
            return Err(UNRESOLVED);
        }
        let points = patch.points();
        if !near(&points) {
            continue;
        }
        let ball = Ball::of(&points);
        let fan = patch.normals(2.0 * ball.r);
        let (done, touch) = if splines {
            facing = met(&points, ball.r, fan.map(|f| f.0), facing, &mut seen);
            if facing.is_empty() {
                continue;
            }
            let apart = fan.is_some_and(|a| {
                facing
                    .iter()
                    .all(|q| q.fan.is_some_and(|b| never_parallel(a, b)))
            });
            let touch = !apart
                && ball.r < 0.05
                && points
                    .iter()
                    .all(|&p| f.offset_of(p).is_some_and(|o| o.distance.abs() <= TOUCH));
            (apart, touch)
        } else {
            if other.clear_of(&points, &ball) {
                continue;
            }
            let apart = fan
                .zip(other.normals(&ball))
                .is_some_and(|(a, b)| never_parallel(a, b));
            let touch =
                !apart && ball.r < 0.05 && points.iter().all(|&p| other.value(p).abs() <= TOUCH);
            (apart, touch)
        };
        if done || touch || ball.r <= TOUCH {
            for line in patch.sides() {
                seen += settle(line, &other, &facing, &side, &mut seeds)?;
            }
            continue;
        }
        let along_u = wider(&patch, &points, 2.0 * ball.r);
        for half in patch.split(along_u) {
            left.push((half, facing.clone()));
        }
    }
    Ok(seeds)
}

/// Whether a patch is better halved along its first parameter: the one it bends more along.
/// A patch straight along a line of contact is then halved across it alone.
fn wider(patch: &Patch, points: &[Point3], size: f64) -> bool {
    let bend = |along_u: bool| {
        let (n, m) = if along_u {
            (patch.cols, patch.rows)
        } else {
            (patch.rows, patch.cols)
        };
        let at = |line: usize, k: usize| {
            points[if along_u {
                k * patch.cols + line
            } else {
                line * patch.cols + k
            }]
        };
        let length = (0..n)
            .map(|line| {
                (1..m)
                    .map(|k| at(line, k).distance_to(at(line, k - 1)))
                    .sum::<f64>()
            })
            .fold(0.0, f64::max);
        // A little for the length alone, for a patch flat both ways.
        length * (patch.steps(along_u, size).map_or(2.0, |f| f.1) + 0.02)
    };
    bend(true) >= bend(false)
}

/// Those of the other spline's patches the hull of `points` can meet, halved until none is
/// much larger than it. `own` is a likely direction to part them along.
fn met(
    points: &[Point3],
    r: f64,
    own: Option<Vector3>,
    mut facing: Vec<Facing>,
    seen: &mut usize,
) -> Vec<Facing> {
    let mut out = Vec::new();
    while let Some(q) = facing.pop() {
        *seen += 1;
        let mut likely = vec![Vector3::X, Vector3::Y, Vector3::Z];
        likely.extend(own);
        likely.extend(q.fan.map(|f| f.0));
        likely.push(q.points[0] - points[0]);
        if parted(points, &q.points, &likely) {
            continue;
        }
        if q.r > 2.0 * r && q.r > TOUCH {
            let [a, b] = q.patch.split(wider(&q.patch, &q.points, 2.0 * q.r));
            facing.extend([Facing::of(a), Facing::of(b)]);
        } else {
            out.push(q);
        }
    }
    out
}

/// The directions of a curve: those of its control polygon, widened by unequal weights.
fn course(line: &[[f64; 4]], points: &[Point3], size: f64) -> Option<Fan> {
    let axis = (points[points.len() - 1] - points[0]).try_normalized()?;
    let mut widest: f64 = 0.0;
    for (h, p) in line.windows(2).zip(points.windows(2)) {
        let d = p[1] - p[0];
        let slack = ((h[1][3] - h[0][3]) / h[1][3]).abs() * size;
        let along = d.dot(axis) - slack;
        let across = (d - axis * d.dot(axis)).length() + slack;
        if across <= 1e-14 * size && along >= -1e-14 * size {
            continue;
        }
        if along <= 0.0 {
            return None;
        }
        widest = widest.max(across.atan2(along));
    }
    Some((axis, widest))
}

/// Finds every crossing of a side of a patch with the other surface; the work done.
///
/// # Errors
/// [`GeomError::InternalValidation`] when the search runs out of room.
fn settle(
    line: Vec<[f64; 4]>,
    other: &Other<'_>,
    facing: &[Facing],
    side: &dyn Fn(Point3) -> Option<f64>,
    seeds: &mut Vec<Point3>,
) -> Result<usize, GeomError> {
    let splines = matches!(other, Other::Spline);
    let mut seen = 0;
    let mut left = vec![(line, facing.to_vec())];
    while let Some((line, mut facing)) = left.pop() {
        seen += 1;
        if seen > MOST_PATCHES {
            return Err(UNRESOLVED);
        }
        let points: Vec<Point3> = line.iter().map(|&h| place(h)).collect();
        let ball = Ball::of(&points);
        if ball.r <= 1e-14 {
            continue; // a side drawn together to a point
        }
        let toward = if splines {
            facing = met(&points, ball.r, None, facing, &mut seen);
            if facing.is_empty() {
                continue;
            }
            facing.iter().map(|q| q.fan).collect::<Option<Vec<_>>>()
        } else {
            if other.clear_of(&points, &ball) {
                continue;
            }
            other.normals(&ball).map(|n| vec![n])
        };
        // Nowhere square to the other surface's normals, the curve only comes nearer or only
        // goes away.
        let steady = course(&line, &points, 2.0 * ball.r)
            .zip(toward)
            .is_some_and(|(c, fans)| {
                let lean = |n: &Fan| {
                    let a = c.0.dot(n.0).clamp(-1.0, 1.0).acos();
                    let room = std::f64::consts::FRAC_PI_2 - c.1 - n.1 - 1e-9;
                    if a < room {
                        1
                    } else if std::f64::consts::PI - a < room {
                        -1
                    } else {
                        0
                    }
                };
                let first = fans.first().map_or(0, lean);
                first != 0 && fans.iter().all(|n| lean(n) == first)
            });
        let (a, b) = (side(points[0]), side(points[points.len() - 1]));
        if (steady && a.is_some() && b.is_some()) || ball.r <= TOUCH {
            seeds.extend(crossing(&line, side));
            continue;
        }
        let on = |p: &Point3| side(*p).is_some_and(|v| v.abs() <= TOUCH);
        if ball.r < 0.05 && points.iter().all(on) {
            // Along the other surface: a curve of the intersection if they cross here.
            seeds.push(points[0]);
            continue;
        }
        let (low, high) = halves(&line);
        left.push((high, facing.clone()));
        left.push((low, facing));
    }
    Ok(seen)
}

/// Where a side of a patch whose ends lie to both sides of the other surface crosses it.
fn crossing(line: &[[f64; 4]], side: &dyn Fn(Point3) -> Option<f64>) -> Option<Point3> {
    let at = |t: f64| {
        let mut work = line.to_vec();
        while work.len() > 1 {
            work = work.windows(2).map(|w| blend(w[0], w[1], t)).collect();
        }
        place(work[0])
    };
    let (a, b) = (side(at(0.0))?, side(at(1.0))?);
    if (a < 0.0) == (b < 0.0) {
        return None;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..60 {
        let m = 0.5 * (lo + hi);
        if (side(at(m))? < 0.0) == (a < 0.0) {
            lo = m;
        } else {
            hi = m;
        }
    }
    Some(at(0.5 * (lo + hi)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::{Sphere, Torus};
    use cw_nurbs::NurbsSurfaceProperties as Flags;

    fn all(_: &[Point3]) -> bool {
        true
    }

    /// The patch's point at its middle and at its corners.
    fn points_on(p: &Patch) -> Vec<Point3> {
        let mid = p.split(true)[0].split(false)[0].clone();
        let last = mid.net.len() - 1;
        vec![
            place(p.net[0]),
            place(p.net[p.net.len() - 1]),
            place(mid.net[last]),
        ]
    }

    #[test]
    fn patches_lie_on_their_surface() {
        // a tube closed on itself by a periodic spline
        let ring: Vec<(f64, f64)> = (0..6)
            .map(|k| f64::from(k) * std::f64::consts::FRAC_PI_3)
            .map(|a| (2.0 * a.cos(), 1.5 * a.sin()))
            .collect();
        let mut net = Vec::new();
        for i in 0..9 {
            for z in [0.0, 1.0] {
                net.push(Point3::new(ring[i % 6].0, ring[i % 6].1, z));
            }
        }
        let around: Vec<f64> = (0..13).map(f64::from).collect();
        let tube = NurbsSurface::create(
            3,
            1,
            9,
            2,
            &net,
            &around,
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            Flags::PERIODIC,
            Flags::OPEN,
        )
        .expect("a tube");
        let ball = Sphere::create(Point3::new(1.0, 2.0, 3.0), 2.0).expect("a sphere");
        let axis = Vector3::new(0.3, 0.4, 0.5);
        let ring = Torus::create(Point3::ORIGIN, axis, 2.0, 0.5).expect("a torus");
        for s in [
            Surface::Nurbs(tube),
            Surface::Sphere(ball),
            Surface::Torus(ring),
        ] {
            let found = patches(&s, None, None, &all).expect("patches");
            assert!(found.len() >= 6, "{}", found.len());
            for p in found.iter().flat_map(points_on) {
                assert!(s.distance_to(p) < 1e-9, "{p:?} of {:?}", s.surface_type());
            }
        }
    }

    #[test]
    fn a_hull_is_told_clear_of_every_kind_of_surface_only_when_it_is() {
        let ball = |x: f64, r: f64| {
            Surface::Sphere(Sphere::create(Point3::new(x, 0.1, 0.2), r).expect("a sphere"))
        };
        let torus =
            Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 2.0, 0.5).expect("a torus"));
        let region = BoundingBox3::new(Point3::new(-4.0, -4.0, -4.0), Point3::new(4.0, 4.0, 4.0));
        let seeds = |g: &Surface, f: &Surface| {
            closed_curve_seeds(g, f, [None, None], None, &region)
                .expect("a search that ends")
                .len()
        };
        // far off, just off, just through, and swallowed whole
        for (x, meets) in [
            (3.5, false),
            (2.563_75, false),
            (2.563_72, true),
            (2.0, false),
        ] {
            let r = if x == 2.0 { 0.2 } else { 0.1 };
            let near = ball(x, r);
            let reach = torus
                .offset_of(Point3::new(x, 0.1, 0.2))
                .expect("an offset");
            assert_eq!(reach.distance.abs() < r, meets, "{x} {reach:?}");
            assert_eq!(seeds(&torus, &near) > 0, meets, "{x}");
            assert_eq!(seeds(&near, &torus) > 0, meets, "{x}");
        }
    }
}
