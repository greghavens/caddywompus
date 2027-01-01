//! Meeting a constraint with the freedom fixed points leave: when neither entity can move as
//! a whole, the points of both that are free move the least way that meets the constraint.
//!
//! The unknowns are the positions of the free points of the two entities and of the lines,
//! circles and arcs on a constrained point, and the radii of their circles. The equations are
//! the constraint, the constraints and driving dimensions on those entities that hold now, and
//! for an arc that its ends are equally far from its centre. The solution is the one nearest
//! to where the unknowns are, found by repeated linear least-distance steps.

use std::collections::BTreeSet;

use cw_geom::Arc3D;
use cw_math::{Matrix4, Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::contact::{Round, ends, joint, middle_of, touching_shift};
use crate::edit_plan::EditPlan;
use crate::entity::{CurveGeometry, EntityId, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, reflect_curve, scale_about_point, transform_curve};
use crate::solve::{centre_of, features, radius_of};
use crate::trim::nearest_on_carrier;

/// The distance within which a sketch point is a curve's defining point, and an equation
/// counts as met before the move.
const NEAR: f64 = 1e-6;
/// The largest error of a solution.
const MET: f64 = 1e-10;

fn conflict() -> SketchError {
    SketchError::InvalidGeometry("constraint_conflict")
}

/// A place that may move: two coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Place {
    /// A sketch point.
    Point(EntityId),
    /// A defining point of a curve that no sketch point is on, by its place among them.
    Own(EntityId, usize),
}

/// A defining point of a curve: where it is, and which unknown place it is, if free.
#[derive(Clone, Copy, Debug)]
struct Anchor {
    at: Point3,
    place: Option<usize>,
}

/// A curve that follows its anchors, and its radius where that is an unknown of its own.
#[derive(Clone, Debug)]
struct Follower {
    id: EntityId,
    geometry: CurveGeometry,
    anchors: Vec<Anchor>,
    radius: Option<usize>,
}

/// An equation of the solve.
#[derive(Clone, Debug)]
enum Equation {
    Constraint(GeometricConstraint, Option<[usize; 2]>),
    /// The driving dimension at a place in the sketch's list.
    Dimension(usize),
    /// The arc at a place among the followers has its ends at one distance.
    Arc(usize),
}

struct Problem<'a> {
    sketch: &'a Sketch,
    places: Vec<Place>,
    followers: Vec<Follower>,
    equations: Vec<Equation>,
    start: Vec<f64>,
}

fn line_direction(l: &SketchLine) -> Option<Vector3> {
    l.direction().try_normalized()
}

/// The signed distance of `p` from the line `l`.
fn off_line(l: &SketchLine, p: Point3) -> Option<f64> {
    Some(line_direction(l)?.cross(p - l.start()).z)
}

fn curve_of(sketch: &Sketch, plan: &EditPlan, id: EntityId) -> Option<CurveGeometry> {
    match plan.current(sketch, id)? {
        SketchEntity::Curve(c) => Some(c.curve.clone()),
        _ => None,
    }
}

fn point_of(sketch: &Sketch, plan: &EditPlan, id: EntityId) -> Option<Point3> {
    match plan.current(sketch, id)? {
        SketchEntity::Point(p) => Some(p.point),
        _ => None,
    }
}

/// The error of a constraint on the planned geometry, zero where it is met; `None` for a
/// kind that is not solved here. `joined` are the ends two curves share.
fn error_of(
    s: &Sketch,
    plan: &EditPlan,
    c: &GeometricConstraint,
    joined: Option<[usize; 2]>,
) -> Option<Vec<f64>> {
    use GeometricConstraint as C;
    let curve = |id: &EntityId| curve_of(s, plan, *id);
    let point = |id: &EntityId| point_of(s, plan, *id);
    let line = |id: &EntityId| match curve(id)? {
        CurveGeometry::Line(l) => Some(l),
        _ => None,
    };
    let flat = |v: Vector3| vec![v.x, v.y];
    Some(match c {
        C::Horizontal { line: l } => vec![line_direction(&line(l)?)?.y],
        C::Vertical { line: l } => vec![line_direction(&line(l)?)?.x],
        C::HorizontalPoints { first, second } => vec![point(first)?.y - point(second)?.y],
        C::VerticalPoints { first, second } => vec![point(first)?.x - point(second)?.x],
        C::Parallel { first, second } => {
            let (a, b) = (line(first)?, line(second)?);
            vec![line_direction(&a)?.cross(line_direction(&b)?).z]
        }
        C::Perpendicular { first, second } => match (curve(first)?, curve(second)?) {
            (CurveGeometry::Line(a), CurveGeometry::Line(b)) => {
                vec![line_direction(&a)?.dot(line_direction(&b)?)]
            }
            (CurveGeometry::Line(l), g) | (g, CurveGeometry::Line(l)) => {
                vec![off_line(&l, centre_of(&g)?)?]
            }
            _ => return None,
        },
        C::Collinear { first, second } => {
            let (a, b) = (line(first)?, line(second)?);
            vec![off_line(&a, b.start())?, off_line(&a, b.end())?]
        }
        C::Equal { first, second } => match (curve(first)?, curve(second)?) {
            (CurveGeometry::Line(a), CurveGeometry::Line(b)) => {
                vec![a.direction().length() - b.direction().length()]
            }
            (a, b) => vec![radius_of(&a)? - radius_of(&b)?],
        },
        C::Concentric { first, second } => {
            flat(centre_of(&curve(first)?)? - centre_of(&curve(second)?)?)
        }
        C::MidPoint { line, point: p } => flat(middle_of(&curve(line)?)? - point(p)?),
        C::Coincident { first, second } => {
            let p = point(first)?;
            if let Some(q) = point(second) {
                flat(p - q)
            } else {
                match curve(second)? {
                    CurveGeometry::Line(l) => vec![off_line(&l, p)?],
                    g => match radius_of(&g) {
                        Some(r) => vec![centre_of(&g)?.distance_to(p) - r],
                        None => flat(nearest_on_carrier(&g, p)? - p),
                    },
                }
            }
        }
        C::Symmetry {
            first,
            second,
            line: axis,
        } => {
            let axis = line(axis)?;
            let d = line_direction(&axis)?;
            let image = |p: Point3| {
                let v = p - axis.start();
                axis.start() + d * (2.0 * v.dot(d)) - v
            };
            if let (Some(p), Some(q)) = (point(first), point(second)) {
                return Some(flat(image(p) - q));
            }
            let (a, b) = (
                reflect_curve(&curve(first)?, axis.start(), d)?,
                curve(second)?,
            );
            match (&a, &b) {
                (CurveGeometry::Circle(_), CurveGeometry::Circle(_)) => {
                    let mut out = flat(centre_of(&a)? - centre_of(&b)?);
                    out.push(radius_of(&a)? - radius_of(&b)?);
                    out
                }
                _ => {
                    let (p, q) = (features(&a), features(&b));
                    let same: f64 = p.iter().zip(&q).map(|(p, q)| p.distance_to(*q)).sum();
                    let turned: f64 = match (p.as_slice(), q.as_slice()) {
                        ([.., a, b], [.., c, d]) => a.distance_to(*d) + b.distance_to(*c),
                        _ => f64::MAX,
                    };
                    let mut q = q;
                    if turned < same {
                        let n = q.len();
                        q.swap(n - 1, n - 2);
                    }
                    (p.len() == q.len()).then_some(())?;
                    p.iter().zip(&q).flat_map(|(p, q)| flat(*p - *q)).collect()
                }
            }
        }
        C::Tangent { first, second } => {
            let (a, b) = (curve(first)?, curve(second)?);
            if let Some([i, j]) = joined {
                let (p, q) = (ends(&a)?[i], ends(&b)?[j]);
                let mut out = flat(p.at - q.at);
                out.push(p.into.cross(q.into).z);
                return Some(out);
            }
            match (&a, &b) {
                (CurveGeometry::Line(l), g) | (g, CurveGeometry::Line(l)) => {
                    let round = Round::of(g)?;
                    let across = Vector3::Z.cross(line_direction(l)?);
                    vec![off_line(l, round.centre)?.abs() - round.extent(across)]
                }
                (g, h) => match (radius_of(g), radius_of(h)) {
                    (Some(r), Some(t)) => {
                        let d = centre_of(g)?.distance_to(centre_of(h)?);
                        let (out, inside) = (d - (r + t), d - (r - t).abs());
                        vec![if out.abs() <= inside.abs() {
                            out
                        } else {
                            inside
                        }]
                    }
                    _ => vec![touching_shift(&Round::of(g)?, &Round::of(h)?).length()],
                },
            }
        }
        C::Smooth { first, second } => {
            let [i, j] = joined?;
            let (p, q) = (ends(&curve(first)?)?[i], ends(&curve(second)?)?[j]);
            let mut out = flat(p.at - q.at);
            out.push(p.into.cross(q.into).z);
            out.extend(flat(p.curvature - q.curvature));
            out
        }
        C::Polygon { .. } | C::CoincidentToSurface { .. } => return None,
    })
}

impl<'a> Problem<'a> {
    fn new(sketch: &'a Sketch, c: &GeometricConstraint) -> Option<Self> {
        // The points a fixed curve has stay with it.
        let mut fixed = BTreeSet::new();
        let mut on_points = BTreeSet::new();
        let of = c.entities();
        for e in sketch.iter() {
            match e {
                SketchEntity::Curve(c) if c.is_fixed() => fixed.extend(c.point_refs().iter()),
                SketchEntity::Point(p) if p.is_fixed() => {
                    fixed.insert(e.id());
                }
                _ => {}
            }
            if matches!(e, SketchEntity::Point(_)) && of.contains(&e.id()) {
                on_points.insert(e.id());
            }
        }
        let mut problem = Self {
            sketch,
            places: Vec::new(),
            followers: Vec::new(),
            equations: vec![Equation::Constraint(c.clone(), None)],
            start: Vec::new(),
        };
        // The axis of a symmetry stays: it is what the two sides are measured by.
        let axis = match c {
            GeometricConstraint::Symmetry { line, .. } => Some(*line),
            _ => None,
        };
        let mut taking_part: BTreeSet<EntityId> = of.iter().copied().collect();
        for id in &on_points {
            let at = point_of(sketch, &EditPlan::default(), *id)?;
            if !fixed.contains(id) {
                problem.place(Place::Point(*id), at);
            }
        }
        for e in sketch.iter() {
            let SketchEntity::Curve(curve) = e else {
                continue;
            };
            let named = of.contains(&e.id()) && axis != Some(e.id());
            let tied = curve.point_refs().iter().any(|p| on_points.contains(p));
            if curve.is_fixed() || !(named || tied) {
                continue;
            }
            taking_part.insert(e.id());
            let round = matches!(curve.curve, CurveGeometry::Circle(_));
            let arc = matches!(&curve.curve, CurveGeometry::Arc(a) if a.normal().z > 0.0);
            if !(round || arc || matches!(curve.curve, CurveGeometry::Line(_))) {
                continue;
            }
            let anchors = features(&curve.curve)
                .into_iter()
                .enumerate()
                .map(|(i, at)| {
                    let point = curve.point_refs().iter().copied().find(|p| {
                        point_of(sketch, &EditPlan::default(), *p)
                            .is_some_and(|q| q.distance_to(at) <= NEAR)
                    });
                    let place = match point {
                        Some(p) if fixed.contains(&p) => None,
                        Some(p) => Some(problem.place(Place::Point(p), at)),
                        None => Some(problem.place(Place::Own(e.id(), i), at)),
                    };
                    Anchor { at, place }
                })
                .collect::<Vec<_>>();
            if anchors.iter().any(|a| a.at.z.abs() > NEAR) {
                return None;
            }
            if arc {
                problem
                    .equations
                    .push(Equation::Arc(problem.followers.len()));
            }
            problem.followers.push(Follower {
                id: e.id(),
                geometry: curve.curve.clone(),
                anchors,
                radius: None,
            });
        }
        // The radii come after the places.
        for f in &mut problem.followers {
            if let CurveGeometry::Circle(c) = &f.geometry {
                f.radius = Some(problem.start.len());
                problem.start.push(c.radius());
            }
        }
        for p in &problem.places {
            if let Place::Point(id) = p {
                taking_part.insert(*id);
            }
        }
        if let Equation::Constraint(c, joined) = &mut problem.equations[0] {
            *joined = shared_ends(sketch, c);
        }
        // What holds between them now goes on holding.
        let now = EditPlan::default();
        let met = |e: Option<Vec<f64>>| e.is_some_and(|e| e.iter().all(|v| v.abs() <= NEAR));
        for other in &sketch.constraints {
            let joined = shared_ends(sketch, other);
            if other.entities().iter().any(|e| taking_part.contains(e))
                && met(error_of(sketch, &now, other, joined))
            {
                problem
                    .equations
                    .push(Equation::Constraint(other.clone(), joined));
            }
        }
        for (i, d) in sketch.dimensions.iter().enumerate() {
            if d.is_driving() && taking_part.iter().any(|e| d.kind().references(*e)) {
                problem.equations.push(Equation::Dimension(i));
            }
        }
        Some(problem)
    }

    /// The number of a place among the unknowns.
    fn place(&mut self, place: Place, at: Point3) -> usize {
        if let Some(i) = self.places.iter().position(|p| *p == place) {
            return i;
        }
        self.places.push(place);
        self.start.extend([at.x, at.y]);
        self.places.len() - 1
    }

    /// The geometry the unknowns `x` give.
    fn plan(&self, x: &[f64]) -> Option<EditPlan> {
        let mut plan = EditPlan::default();
        for (i, place) in self.places.iter().enumerate() {
            if let Place::Point(id) = place {
                let to = Point3::new(x[2 * i], x[2 * i + 1], 0.0);
                plan.move_point(self.sketch, *id, to).ok()?;
            }
        }
        for f in &self.followers {
            let at = |i: usize| {
                f.anchors[i].place.map_or(f.anchors[i].at, |p| {
                    Point3::new(x[2 * p], x[2 * p + 1], 0.0)
                })
            };
            let curve = match &f.geometry {
                CurveGeometry::Line(_) => {
                    let l = SketchLine::new(at(0), at(1));
                    (l.direction().length() > NEAR).then_some(CurveGeometry::Line(l))?
                }
                CurveGeometry::Circle(c) => {
                    let wanted = x[f.radius?];
                    (wanted > NEAR).then_some(())?;
                    let sized = scale_about_point(c.center(), wanted / c.radius());
                    let sized = transform_curve(&f.geometry, &sized).ok()?;
                    let shift = Matrix4::from_translation(at(0) - c.center());
                    transform_curve(&sized, &shift).ok()?
                }
                _ => {
                    let (c, a, b) = (at(0), at(1), at(2));
                    let r = (a.distance_to(c) + b.distance_to(c)) / 2.0;
                    let u = (a - c).try_normalized()?;
                    let v = b - c;
                    let sweep = v
                        .dot(Vector3::Z.cross(u))
                        .atan2(v.dot(u))
                        .rem_euclid(std::f64::consts::TAU);
                    CurveGeometry::Arc(Arc3D::create_proper(c, Vector3::Z, u, r, 0.0, sweep).ok()?)
                }
            };
            let mut entity = self.sketch.entity_by_id(f.id)?.clone();
            if let SketchEntity::Curve(c) = &mut entity {
                c.curve = curve;
            }
            plan.set(entity);
        }
        Some(plan)
    }

    /// The errors of all equations at `x`.
    fn errors(&self, x: &[f64]) -> Option<Vec<f64>> {
        let plan = self.plan(x)?;
        let mut out = Vec::new();
        for e in &self.equations {
            match e {
                Equation::Constraint(c, joined) => {
                    out.extend(error_of(self.sketch, &plan, c, *joined)?);
                }
                Equation::Dimension(i) => {
                    let d = &self.sketch.dimensions[*i];
                    if let Some(v) =
                        self.sketch
                            .measure_dimension(&plan, d.kind(), d.text_position())
                    {
                        out.push(v - d.value());
                    }
                }
                Equation::Arc(i) => {
                    let at = |k: usize| {
                        let a = self.followers[*i].anchors[k];
                        a.place
                            .map_or(a.at, |p| Point3::new(x[2 * p], x[2 * p + 1], 0.0))
                    };
                    out.push(at(1).distance_to(at(0)) - at(2).distance_to(at(0)));
                }
            }
        }
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    /// The rate of every error with every unknown at `x`, by error.
    fn rates(&self, x: &[f64], count: usize) -> Option<Vec<Vec<f64>>> {
        const STEP: f64 = 1e-6;
        let mut out = vec![vec![0.0; x.len()]; count];
        for i in 0..x.len() {
            let side = |by: f64| {
                let mut x = x.to_vec();
                x[i] += by;
                self.errors(&x).filter(|e| e.len() == count)
            };
            let (up, down) = (side(STEP)?, side(-STEP)?);
            for (row, (u, d)) in out.iter_mut().zip(up.iter().zip(&down)) {
                row[i] = (u - d) / (2.0 * STEP);
            }
        }
        Some(out)
    }

    /// The unknowns nearest to where they are that meet every equation.
    fn solve(&self) -> Option<Vec<f64>> {
        let worst = |e: &[f64]| e.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        // First towards the nearest solution, then, where that does not settle, from the
        // start by the shortest steps alone.
        let mut from = self.start.clone();
        let mut settled = false;
        for _ in 0..80 {
            let Some(e) = self.errors(&from) else { break };
            let Some(rates) = self.rates(&from, e.len()) else {
                break;
            };
            let wanted: Vec<f64> = rates
                .iter()
                .zip(&e)
                .map(|(row, e)| {
                    let gone: f64 = (0..from.len())
                        .map(|i| row[i] * (from[i] - self.start[i]))
                        .sum();
                    gone - e
                })
                .collect();
            let Some(step) = shortest(&rates, &wanted) else {
                break;
            };
            let next: Vec<f64> = self.start.iter().zip(&step).map(|(a, b)| a + b).collect();
            let moved = next
                .iter()
                .zip(&from)
                .fold(0.0, |m: f64, (a, b)| m.max((a - b).abs()));
            from = next;
            if moved < 1e-9 {
                settled = true;
                break;
            }
        }
        let starts = if settled {
            vec![from, self.start.clone()]
        } else {
            vec![self.start.clone()]
        };
        starts.into_iter().find_map(|mut x| {
            for _ in 0..60 {
                let e = self.errors(&x)?;
                if worst(&e) <= MET {
                    return Some(x);
                }
                let rates = self.rates(&x, e.len())?;
                let wanted: Vec<f64> = e.iter().map(|v| -v).collect();
                let step = shortest(&rates, &wanted)?;
                // A step past what the geometry can be, or away from it, is cut short.
                let mut part = 1.0;
                x = loop {
                    let next: Vec<f64> = x.iter().zip(&step).map(|(a, b)| a + b * part).collect();
                    if self.errors(&next).is_some_and(|n| worst(&n) < worst(&e)) {
                        break next;
                    }
                    part /= 2.0;
                    if part < 1e-4 {
                        return None;
                    }
                };
            }
            None
        })
    }
}

/// The shortest vector `x` with `rows·x = wanted`, nearly so where the rows depend on each
/// other.
fn shortest(rows: &[Vec<f64>], wanted: &[f64]) -> Option<Vec<f64>> {
    let n = rows.len();
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let size: f64 = rows.iter().map(|r| dot(r, r)).sum();
    if size <= f64::MIN_POSITIVE {
        return None;
    }
    let mut m: Vec<Vec<f64>> = (0..n)
        .map(|i| {
            let mut row: Vec<f64> = (0..n).map(|j| dot(&rows[i], &rows[j])).collect();
            row[i] += size * 1e-12;
            row.push(wanted[i]);
            row
        })
        .collect();
    for i in 0..n {
        let best = (i..n).max_by(|a, b| m[*a][i].abs().total_cmp(&m[*b][i].abs()))?;
        m.swap(i, best);
        if m[i][i] == 0.0 {
            return None;
        }
        for k in i + 1..n {
            let f = m[k][i] / m[i][i];
            let row = m[i].clone();
            for (a, b) in m[k].iter_mut().zip(&row).skip(i) {
                *a -= f * b;
            }
        }
    }
    let mut y = vec![0.0; n];
    for i in (0..n).rev() {
        let rest: f64 = (i + 1..n).map(|j| m[i][j] * y[j]).sum();
        y[i] = (m[i][n] - rest) / m[i][i];
    }
    let columns = rows.first().map_or(0, Vec::len);
    Some(
        (0..columns)
            .map(|c| (0..n).map(|i| rows[i][c] * y[i]).sum())
            .collect(),
    )
}

/// The ends the two curves of a tangent or curvature constraint share now.
fn shared_ends(sketch: &Sketch, c: &GeometricConstraint) -> Option<[usize; 2]> {
    let (GeometricConstraint::Tangent { first, second }
    | GeometricConstraint::Smooth { first, second }) = c
    else {
        return None;
    };
    let now = EditPlan::default();
    let (a, b) = (
        curve_of(sketch, &now, *first)?,
        curve_of(sketch, &now, *second)?,
    );
    let (p, _, j) = joint(&a, &b)?;
    let i = ends(&a)?
        .iter()
        .position(|e| e.at.distance_to(p.at) <= NEAR)?;
    Some([i, j])
}

impl Sketch {
    /// Plans the least movement of the free points of a constraint's entities that meets it
    /// together with what holds on them now.
    pub(crate) fn plan_least_move(&self, c: &GeometricConstraint) -> Result<EditPlan, SketchError> {
        let problem = Problem::new(self, c).ok_or(conflict())?;
        let x = problem.solve().ok_or(conflict())?;
        let mut plan = problem.plan(&x).ok_or(conflict())?;
        self.reattach(&mut plan, None)?;
        Ok(plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::PointArg;
    use GeometricConstraint as C;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }
    fn line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
            .unwrap()
    }
    fn fixed_line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        let l = line(s, a, b);
        s.set_is_fixed(l, true).unwrap();
        l
    }
    fn fixed_circle(s: &mut Sketch, c: Point3, r: f64) -> EntityId {
        let c = s
            .add_circle_by_center_radius(Some(PointArg::Raw(c)), r)
            .unwrap();
        s.set_is_fixed(c, true).unwrap();
        c
    }
    fn fixed_point(s: &mut Sketch, at: Point3) -> EntityId {
        let id = s.add_raw_point(at);
        s.set_is_fixed(id, true).unwrap();
        id
    }
    fn refs(s: &Sketch, id: EntityId) -> Vec<EntityId> {
        match s.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => c.point_refs().to_vec(),
            other => panic!("{other:?}"),
        }
    }
    fn at(s: &Sketch, id: EntityId) -> Point3 {
        point_of(s, &EditPlan::default(), id).unwrap()
    }

    /// Adds a constraint: it holds, nothing fixed moved, and points and curves agree.
    fn check(name: &str, s: &mut Sketch, c: &C) {
        let still: Vec<(EntityId, Vec<Point3>)> = s
            .iter()
            .filter(|e| e.is_fixed())
            .map(|e| match e {
                SketchEntity::Curve(c) => (e.id(), features(&c.curve)),
                SketchEntity::Point(q) => (e.id(), vec![q.point]),
                SketchEntity::Text(_) => (e.id(), Vec::new()),
            })
            .collect();
        s.add_solved_constraint(c.clone())
            .unwrap_or_else(|e| panic!("{name} {c:?}: {e:?}"));
        assert!(s.holds_now(c), "{name} {c:?}");
        for e in s.iter() {
            let now = match e {
                SketchEntity::Curve(c) => {
                    let own = features(&c.curve);
                    for r in c.point_refs() {
                        assert!(
                            own.iter().any(|q| q.distance_to(at(s, *r)) < 1e-6),
                            "{name}: a curve left its point"
                        );
                    }
                    own
                }
                SketchEntity::Point(q) => vec![q.point],
                SketchEntity::Text(_) => Vec::new(),
            };
            if let Some((_, was)) = still.iter().find(|(id, _)| *id == e.id()) {
                assert!(
                    now.iter().zip(was).all(|(a, b)| a.distance_to(*b) < 1e-12),
                    "{name}: something fixed moved"
                );
            }
        }
    }

    #[test]
    fn a_line_turns_about_its_fixed_end() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 0.), p(3., 0.5));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        let c = fixed_circle(&mut s, p(2., 1.5), 0.5);
        s.add_perpendicular2(Some(l), Some(c)).unwrap();
        // The nearest place of the free end on the line through the centre.
        assert!(at(&s, ends[1]).distance_to(p(2.16, 1.62)) < 1e-7);
        assert!(at(&s, ends[0]).distance_to(p(0., 0.)) < 1e-12);
    }

    #[test]
    fn a_line_puts_its_middle_on_a_point_by_its_free_end() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(1., 0.), p(3., 0.5));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        let middle = fixed_point(&mut s, p(2., 1.));
        s.add_mid_point(Some(middle), Some(l)).unwrap();
        assert!(at(&s, ends[1]).distance_to(p(3., 2.)) < 1e-9);
        assert!(at(&s, ends[0]).distance_to(p(1., 0.)) < 1e-12);
    }

    #[test]
    fn every_constraint_takes_the_freedom_a_fixed_end_leaves() {
        type Other = fn(&mut Sketch, Point3) -> EntityId;
        // The wholly fixed side, given the fixed end of the line.
        let a_line: Other = |s, _| fixed_line(s, p(-2., 3.), p(1., 4.));
        let through: Other = |s, q| fixed_line(s, q + Vector3::new(-2., 3., 0.), q);
        let a_circle: Other = |s, _| fixed_circle(s, p(2., 2.5), 0.7);
        let an_ellipse: Other = |s, _| {
            let e = s
                .add_ellipse(PointArg::Raw(p(2., 3.)), p(3.5, 3.), p(2., 3.8))
                .unwrap();
            s.set_is_fixed(e, true).unwrap();
            e
        };
        let a_point: Other = |s, _| fixed_point(s, p(2., 1.5));
        type Kind = fn(EntityId, EntityId) -> C;
        // The name, the other side, whether the line's free end takes part in place of the
        // line, whether the order can be exchanged, and the constraint of (line, other).
        let kinds: [(&str, Other, bool, bool, Kind); 14] = [
            ("parallel", a_line, false, true, |a, b| C::Parallel {
                first: a,
                second: b,
            }),
            ("perpendicular", a_line, false, true, |a, b| {
                C::Perpendicular {
                    first: a,
                    second: b,
                }
            }),
            ("through a centre", a_circle, false, false, |a, b| {
                C::Perpendicular {
                    first: a,
                    second: b,
                }
            }),
            ("collinear", through, false, true, |a, b| C::Collinear {
                first: a,
                second: b,
            }),
            ("equal", a_line, false, true, |a, b| C::Equal {
                first: a,
                second: b,
            }),
            ("tangent", a_circle, false, true, |a, b| C::Tangent {
                first: a,
                second: b,
            }),
            ("tangent ellipse", an_ellipse, false, true, |a, b| {
                C::Tangent {
                    first: a,
                    second: b,
                }
            }),
            ("line on a point", a_point, false, false, |a, b| {
                C::Coincident {
                    first: b,
                    second: a,
                }
            }),
            ("middle", a_point, false, false, |a, b| C::MidPoint {
                line: a,
                point: b,
            }),
            ("end on a point", a_point, true, true, |a, b| {
                C::Coincident {
                    first: a,
                    second: b,
                }
            }),
            ("end on a circle", a_circle, true, false, |a, b| {
                C::Coincident {
                    first: a,
                    second: b,
                }
            }),
            ("end in a middle", a_line, true, false, |a, b| C::MidPoint {
                line: b,
                point: a,
            }),
            ("level", a_point, true, true, |a, b| C::HorizontalPoints {
                first: a,
                second: b,
            }),
            ("plumb", a_point, true, true, |a, b| C::VerticalPoints {
                first: a,
                second: b,
            }),
        ];
        for (name, other, by_end, both, kind) in kinds {
            for held in [0, 1] {
                for exchanged in [false, true] {
                    if exchanged && !both {
                        continue;
                    }
                    let mut s = Sketch::new("s", Matrix4::IDENTITY);
                    let l = line(&mut s, p(0.2, 0.1), p(3., 0.5));
                    let ends = refs(&s, l);
                    s.set_is_fixed(ends[held], true).unwrap();
                    let q = at(&s, ends[held]);
                    let b = other(&mut s, q);
                    let a = if by_end { ends[1 - held] } else { l };
                    let c = if exchanged { kind(b, a) } else { kind(a, b) };
                    check(&format!("{name}, end {held} fixed"), &mut s, &c);
                }
            }
        }
        // One entity alone.
        for held in [0, 1] {
            for level in [true, false] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let l = line(&mut s, p(0.2, 0.1), p(3., 2.5));
                let ends = refs(&s, l);
                s.set_is_fixed(ends[held], true).unwrap();
                let c = if level {
                    C::Horizontal { line: l }
                } else {
                    C::Vertical { line: l }
                };
                check("axis", &mut s, &c);
            }
        }
        // Mirrored lines and points: the image of the fixed end is where it must be.
        for held in [0, 1] {
            for exchanged in [false, true] {
                for points in [false, true] {
                    let mut s = Sketch::new("s", Matrix4::IDENTITY);
                    let axis = fixed_line(&mut s, p(0., -5.), p(0., 5.));
                    let l = line(&mut s, p(1., 1.), p(3., 0.5));
                    let ends = refs(&s, l);
                    s.set_is_fixed(ends[held], true).unwrap();
                    let q = at(&s, ends[held]);
                    let (a, b) = if points {
                        (ends[1 - held], fixed_point(&mut s, p(-2., 2.)))
                    } else {
                        (l, fixed_line(&mut s, p(-q.x, q.y), p(-2., 2.)))
                    };
                    let (first, second) = if exchanged { (b, a) } else { (a, b) };
                    let c = C::Symmetry {
                        first,
                        second,
                        line: axis,
                    };
                    check(&format!("mirrored, points {points}"), &mut s, &c);
                }
            }
        }
        // An arc held by an end or its centre, against a fixed circle.
        for held in [0, 1, 2] {
            for (name, kind) in [
                (
                    "concentric",
                    (|a, b| C::Concentric {
                        first: a,
                        second: b,
                    }) as Kind,
                ),
                ("equal radius", |a, b| C::Equal {
                    first: a,
                    second: b,
                }),
                ("tangent arc", |a, b| C::Tangent {
                    first: a,
                    second: b,
                }),
            ] {
                if held == 0 && name == "concentric" {
                    continue;
                }
                for exchanged in [false, true] {
                    let mut s = Sketch::new("s", Matrix4::IDENTITY);
                    let arc = s
                        .add_arc_by_center_start_sweep(
                            Some(PointArg::Raw(p(0., 0.))),
                            Some(PointArg::Raw(p(1., 0.))),
                            1.2,
                        )
                        .unwrap();
                    let ends = refs(&s, arc);
                    s.set_is_fixed(ends[held], true).unwrap();
                    let b = fixed_circle(&mut s, p(0.4, 2.2), 0.8);
                    let c = if exchanged {
                        kind(b, arc)
                    } else {
                        kind(arc, b)
                    };
                    check(&format!("{name}, point {held} fixed"), &mut s, &c);
                }
            }
        }
        // A spline held at its far end takes a fixed line's curvature.
        for exchanged in [false, true] {
            let mut s = Sketch::new("s", Matrix4::IDENTITY);
            let l = fixed_line(&mut s, p(-3., 0.), p(0., 0.));
            let points =
                [p(0., 0.), p(1., 2.), p(3., 1.)].map(crate::creators::SplinePointArg::Raw);
            let sp = s.add_fitted_spline(&points).unwrap();
            let far = refs(&s, sp)[2];
            s.set_is_fixed(far, true).unwrap();
            let (first, second) = if exchanged { (l, sp) } else { (sp, l) };
            check("smooth", &mut s, &C::Smooth { first, second });
        }
    }

    #[test]
    fn what_holds_goes_on_holding_and_the_impossible_is_refused() {
        // A level line with one end fixed and its length driven has no way to a point off it.
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 0.), p(3., 0.));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        s.add_horizontal(Some(l)).unwrap();
        let off = fixed_point(&mut s, p(1., 1.));
        let before = s.positions();
        assert!(s.add_coincident(Some(off), Some(l)).is_err());
        assert_eq!(s.positions(), before);
        assert_eq!(s.constraints().len(), 1);
        // To a circle above it only its length can change.
        let c = fixed_circle(&mut s, p(5., 0.5), 1.);
        s.add_coincident(Some(ends[1]), Some(c)).unwrap();
        let end = at(&s, ends[1]);
        assert!(end.y.abs() < 1e-9 && (end.x - (5. - 0.75_f64.sqrt())).abs() < 1e-7);
        // A driven length turns the line instead.
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 0.), p(3., 0.));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        s.add_distance_dimension(
            ends[0],
            ends[1],
            crate::DimensionOrientations::Aligned,
            p(1., -1.),
            true,
        )
        .unwrap();
        let level = fixed_point(&mut s, p(9., 1.));
        s.add_horizontal_points(Some(ends[1]), Some(level)).unwrap();
        let end = at(&s, ends[1]);
        assert!((end.y - 1.).abs() < 1e-9 && (end.x - 8_f64.sqrt()).abs() < 1e-7);
    }
}
