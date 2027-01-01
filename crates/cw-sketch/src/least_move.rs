//! Meeting a constraint with the freedom fixed points leave: when neither entity can move as
//! a whole, the points of both that are free move the least way that meets the constraint.
//!
//! The unknowns are the positions of the free points of the two entities and of the lines,
//! circles and arcs on a constrained point, and the radii of their circles. What lies on the
//! sketch plane moves on it; 3D geometry moves in space, and so does the rest when nothing
//! else will do. The equations are the constraint, the constraints and driving dimensions on
//! those entities that hold now, and for an arc that its ends are equally far from its centre.
//! The solution is the one nearest to where the unknowns are, found by repeated linear
//! least-distance steps.
//!
//! Some starts give no direction to go in: parallel lines turn as well one way as the other
//! to become perpendicular, and a point at a circle's centre is as near to all of it. Then
//! the solve starts from the free curves turned, and the free points shifted, both ways. A
//! line that would lose most of its length turns with its length kept instead, when it can.

use std::collections::{BTreeMap, BTreeSet};

use cw_geom::Arc3D;
use cw_math::{Matrix4, Point3, Vector3};

use crate::constraints::GeometricConstraint;
use crate::contact::{End, Round, ends, joint, middle_of, reflect};
use crate::edit_plan::EditPlan;
use crate::entity::{CurveGeometry, EntityId, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, reflect_curve, scale_about_point, transform_curve};
use crate::solve::{centre_of, features, radius_of};
use crate::touch::{Carrier, error_at, followed, near_touches};
use crate::trim::nearest_on_carrier;

/// The distance within which a sketch point is a curve's defining point, and an equation
/// counts as met before the move.
const NEAR: f64 = 1e-6;
/// The largest error of a solution.
const MET: f64 = 1e-10;
/// How many of the places where two curves may come to touch are tried.
const TOUCHES: usize = 6;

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

/// A place among the unknowns: where its coordinates start, and whether the third one is
/// among them.
#[derive(Clone, Copy, Debug)]
struct Unknown {
    place: Place,
    from: usize,
    spatial: bool,
    z: f64,
}

/// How the solve is set up.
#[derive(Clone, Copy, Debug)]
struct Setup {
    /// Everything may leave the sketch plane, not only what is off it.
    spatial: bool,
    /// Lines keep their length.
    sized: bool,
}

/// A place on each of two curves.
type Touching = [f64; 2];

/// An equation of the solve.
#[derive(Clone, Debug)]
enum Equation {
    Constraint(GeometricConstraint, Option<[usize; 2]>),
    /// Two curves touch, at the pair of places with this number.
    Touch(EntityId, EntityId, usize),
    /// The driving dimension at a place in the sketch's list.
    Dimension(usize),
    /// The arc at a place among the followers has its ends at one distance.
    Arc(usize),
    /// The line at a place among the followers has this length.
    Length(usize, f64),
}

/// A curve that does not move: its ends and its course, worked out once.
#[derive(Clone, Debug)]
struct Still {
    ends: Option<[End; 2]>,
    carrier: Option<Carrier>,
}

struct Problem<'a> {
    still: BTreeMap<EntityId, Still>,
    sketch: &'a Sketch,
    places: Vec<Unknown>,
    followers: Vec<Follower>,
    equations: Vec<Equation>,
    /// The constraints to meet, the new one first.
    constraints: Vec<GeometricConstraint>,
    start: Vec<f64>,
    /// How many pairs of curves are to touch.
    touches: usize,
}

fn line_direction(l: &SketchLine) -> Option<Vector3> {
    l.direction().try_normalized()
}

/// The way from the nearest point of the line `l` to `p`.
fn off_line(l: &SketchLine, p: Point3) -> Option<Vector3> {
    let (d, v) = (line_direction(l)?, p - l.start());
    Some(v - d * v.dot(d))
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
    still: &BTreeMap<EntityId, Still>,
) -> Option<Vec<f64>> {
    use GeometricConstraint as C;
    let curve = |id: &EntityId| curve_of(s, plan, *id);
    let point = |id: &EntityId| point_of(s, plan, *id);
    let line = |id: &EntityId| match curve(id)? {
        CurveGeometry::Line(l) => Some(l),
        _ => None,
    };
    let ends_of = |id: &EntityId| match still.get(id) {
        Some(still) => still.ends,
        None => ends(&curve(id)?),
    };
    let flat = |v: Vector3| vec![v.x, v.y, v.z];
    Some(match c {
        C::Horizontal { line: l } => {
            let d = line_direction(&line(l)?)?;
            vec![d.y, d.z]
        }
        C::Vertical { line: l } => {
            let d = line_direction(&line(l)?)?;
            vec![d.x, d.z]
        }
        C::HorizontalPoints { first, second } => vec![point(first)?.y - point(second)?.y],
        C::VerticalPoints { first, second } => vec![point(first)?.x - point(second)?.x],
        C::Parallel { first, second } => {
            let (a, b) = (line(first)?, line(second)?);
            flat(line_direction(&a)?.cross(line_direction(&b)?))
        }
        C::Perpendicular { first, second } => match (curve(first)?, curve(second)?) {
            (CurveGeometry::Line(a), CurveGeometry::Line(b)) => {
                vec![line_direction(&a)?.dot(line_direction(&b)?)]
            }
            (CurveGeometry::Line(l), g) | (g, CurveGeometry::Line(l)) => {
                flat(off_line(&l, centre_of(&g)?)?)
            }
            _ => return None,
        },
        C::Collinear { first, second } => {
            let (a, b) = (line(first)?, line(second)?);
            let mut out = flat(off_line(&a, b.start())?);
            out.extend(flat(off_line(&a, b.end())?));
            out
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
                    CurveGeometry::Line(l) => flat(off_line(&l, p)?),
                    g => match radius_of(&g) {
                        Some(r) => {
                            let v = p - centre_of(&g)?;
                            vec![v.length() - r, v.dot(Round::of(&g)?.normal())]
                        }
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
            let image = |p: Point3| reflect(p, (axis.start(), d));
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
            // Curves that share no end touch anywhere: see `Equation::Touch`.
            let [i, j] = joined?;
            let (p, q) = (ends_of(first)?[i], ends_of(second)?[j]);
            let mut out = flat(p.at - q.at);
            out.extend(flat(p.into.cross(q.into)));
            out
        }
        C::Smooth { first, second } => {
            let [i, j] = joined?;
            let (p, q) = (ends_of(first)?[i], ends_of(second)?[j]);
            let mut out = flat(p.at - q.at);
            out.extend(flat(p.into.cross(q.into)));
            out.extend(flat(p.curvature - q.curvature));
            out
        }
        C::Polygon { .. } | C::CoincidentToSurface { .. } => return None,
    })
}

impl<'a> Problem<'a> {
    fn new(sketch: &'a Sketch, c: &GeometricConstraint, setup: Setup) -> Option<Self> {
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
            still: BTreeMap::new(),
            sketch,
            places: Vec::new(),
            followers: Vec::new(),
            equations: vec![Equation::Constraint(c.clone(), None)],
            constraints: vec![c.clone()],
            start: Vec::new(),
            touches: 0,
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
                problem.place(Place::Point(*id), at, setup.spatial);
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
            let arc = matches!(curve.curve, CurveGeometry::Arc(_));
            let spatial = setup.spatial || !curve.is2d();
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
                        Some(p) => Some(problem.place(Place::Point(p), at, spatial)),
                        None => Some(problem.place(Place::Own(e.id(), i), at, spatial)),
                    };
                    Anchor { at, place }
                })
                .collect::<Vec<_>>();
            if let CurveGeometry::Line(l) = &curve.curve
                && setup.sized
            {
                let length = l.direction().length();
                problem
                    .equations
                    .push(Equation::Length(problem.followers.len(), length));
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
        problem.lay_out();
        // The radii come after the places.
        for f in &mut problem.followers {
            if let CurveGeometry::Circle(c) = &f.geometry {
                f.radius = Some(problem.start.len());
                problem.start.push(c.radius());
            }
        }
        for p in &problem.places {
            if let Place::Point(id) = p.place {
                taking_part.insert(id);
            }
        }
        if problem.start.is_empty() {
            return None;
        }
        problem.equations[0] = problem.equation(c);
        // What holds between them now goes on holding.
        let now = EditPlan::default();
        for other in &sketch.constraints {
            if other.entities().iter().any(|e| taking_part.contains(e))
                && sketch.is_met(&now, other) == Some(true)
            {
                let equation = problem.equation(other);
                problem.equations.push(equation);
                problem.constraints.push(other.clone());
            }
        }
        for c in &problem.constraints {
            let (GeometricConstraint::Tangent { first, second }
            | GeometricConstraint::Smooth { first, second }) = c
            else {
                continue;
            };
            for id in [first, second] {
                if problem.followers.iter().all(|f| f.id != *id)
                    && let Some(g) = curve_of(sketch, &now, *id)
                {
                    problem.still.entry(*id).or_insert_with(|| Still {
                        ends: ends(&g),
                        carrier: Carrier::of(&g),
                    });
                }
            }
        }
        for (i, d) in sketch.dimensions.iter().enumerate() {
            if d.is_driving() && taking_part.iter().any(|e| d.kind().references(*e)) {
                problem.equations.push(Equation::Dimension(i));
            }
        }
        Some(problem)
    }

    /// The equation of a constraint.
    fn equation(&mut self, c: &GeometricConstraint) -> Equation {
        let joined = shared_ends(self.sketch, c);
        match c {
            GeometricConstraint::Tangent { first, second } if joined.is_none() => {
                self.touches += 1;
                Equation::Touch(*first, *second, self.touches - 1)
            }
            _ => Equation::Constraint(c.clone(), joined),
        }
    }

    /// The number of a place among the unknowns. One that is off the plane, or is asked to
    /// be for one of the curves on it, moves in space.
    fn place(&mut self, place: Place, at: Point3, spatial: bool) -> usize {
        let spatial = spatial || at.z.abs() > NEAR;
        if let Some(i) = self.places.iter().position(|p| p.place == place) {
            self.places[i].spatial |= spatial;
            return i;
        }
        // The coordinates are laid out when all places are known.
        self.start.extend([at.x, at.y, at.z]);
        self.places.push(Unknown {
            place,
            from: 0,
            spatial,
            z: at.z,
        });
        self.places.len() - 1
    }

    /// Gives every place its coordinates among the unknowns.
    fn lay_out(&mut self) {
        let all = std::mem::take(&mut self.start);
        for (p, at) in self.places.iter_mut().zip(all.chunks(3)) {
            p.from = self.start.len();
            self.start.extend(&at[..if p.spatial { 3 } else { 2 }]);
        }
    }

    /// Where a place is at `x`.
    fn position(&self, x: &[f64], place: usize) -> Point3 {
        let p = &self.places[place];
        let z = if p.spatial { x[p.from + 2] } else { p.z };
        Point3::new(x[p.from], x[p.from + 1], z)
    }

    /// Where a defining point is at `x`.
    fn anchor(&self, x: &[f64], a: &Anchor) -> Point3 {
        a.place.map_or(a.at, |p| self.position(x, p))
    }

    /// The geometry the unknowns `x` give.
    fn plan(&self, x: &[f64]) -> Option<EditPlan> {
        let mut plan = EditPlan::default();
        for (i, p) in self.places.iter().enumerate() {
            if let Place::Point(id) = p.place {
                plan.move_point(self.sketch, id, self.position(x, i)).ok()?;
            }
        }
        for f in &self.followers {
            let at = |i: usize| self.anchor(x, &f.anchors[i]);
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
                CurveGeometry::Arc(arc) => {
                    let (c, a, b) = (at(0), at(1), at(2));
                    let r = (a.distance_to(c) + b.distance_to(c)) / 2.0;
                    let (u, v) = ((a - c).try_normalized()?, b - c);
                    // The plane of its points; an arc of half a turn keeps its own.
                    let across = u.cross(v);
                    let n = if across.length() > NEAR * r {
                        across * across.dot(arc.normal()).signum()
                    } else {
                        arc.normal() - u * arc.normal().dot(u)
                    };
                    let n = n.try_normalized()?;
                    let sweep = v
                        .dot(n.cross(u))
                        .atan2(v.dot(u))
                        .rem_euclid(std::f64::consts::TAU);
                    CurveGeometry::Arc(Arc3D::create_proper(c, n, u, r, 0.0, sweep).ok()?)
                }
                _ => return None,
            };
            let mut entity = self.sketch.entity_by_id(f.id)?.clone();
            if let SketchEntity::Curve(c) = &mut entity {
                c.curve = curve;
            }
            plan.set(entity);
        }
        Some(plan)
    }

    /// Where the pairs of curves that are to touch come nearest to it at `x`, from where they
    /// did close by.
    fn follow(&self, x: &[f64], at: &[Touching]) -> Option<Vec<Touching>> {
        let plan = self.plan(x)?;
        let pairs = self.equations.iter().filter_map(|e| match e {
            Equation::Touch(first, second, i) => Some((first, second, at[*i])),
            _ => None,
        });
        pairs
            .map(|(a, b, near)| {
                followed(&self.carrier(&plan, *a)?, &self.carrier(&plan, *b)?, near)
            })
            .collect()
    }

    /// The errors of all equations at `x`, the curves that are to touch doing so near `at`.
    fn errors(&self, x: &[f64], at: &[Touching]) -> Option<Vec<f64>> {
        let plan = self.plan(x)?;
        let mut out = Vec::new();
        for e in &self.equations {
            match e {
                Equation::Constraint(c, joined) => {
                    out.extend(error_of(self.sketch, &plan, c, *joined, &self.still)?);
                }
                Equation::Touch(first, second, i) => {
                    let of = |id| self.carrier(&plan, id);
                    let (a, b) = (of(*first)?, of(*second)?);
                    let [gap, turn] = error_at(&a, &b, followed(&a, &b, at[*i])?)?;
                    out.extend([gap.x, gap.y, gap.z, turn.x, turn.y, turn.z]);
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
                    let at = |k: usize| self.anchor(x, &self.followers[*i].anchors[k]);
                    out.push(at(1).distance_to(at(0)) - at(2).distance_to(at(0)));
                }
                Equation::Length(i, length) => {
                    let at = |k: usize| self.anchor(x, &self.followers[*i].anchors[k]);
                    out.push(at(0).distance_to(at(1)) - length);
                }
            }
        }
        out.iter().all(|v| v.is_finite()).then_some(out)
    }

    /// The rate of every error with every unknown at `x`, by error.
    fn rates(&self, x: &[f64], at: &[Touching], count: usize) -> Option<Vec<Vec<f64>>> {
        const STEP: f64 = 1e-6;
        let mut out = vec![vec![0.0; x.len()]; count];
        for i in 0..x.len() {
            let side = |by: f64| {
                let mut x = x.to_vec();
                x[i] += by;
                self.errors(&x, at).filter(|e| e.len() == count)
            };
            let (up, down) = (side(STEP)?, side(-STEP)?);
            for (row, (u, d)) in out.iter_mut().zip(up.iter().zip(&down)) {
                row[i] = (u - d) / (2.0 * STEP);
            }
        }
        Some(out)
    }

    /// From `from` towards the solution nearest to where the unknowns are; `None` when the
    /// steps do not settle.
    fn nearest(&self, from: &[f64], at: &[Touching]) -> Option<(Vec<f64>, Vec<Touching>)> {
        let (mut from, mut at) = (from.to_vec(), at.to_vec());
        for _ in 0..60 {
            let e = self.errors(&from, &at)?;
            let rates = self.rates(&from, &at, e.len())?;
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
            let step = shortest(&rates, &wanted)?;
            let next: Vec<f64> = self.start.iter().zip(&step).map(|(a, b)| a + b).collect();
            let moved = next
                .iter()
                .zip(&from)
                .fold(0.0, |m: f64, (a, b)| m.max((a - b).abs()));
            from = next;
            at = self.follow(&from, &at)?;
            if moved < 1e-9 {
                return Some((from, at));
            }
        }
        None
    }

    /// The course of a curve as planned.
    fn carrier(&self, plan: &EditPlan, id: EntityId) -> Option<Carrier> {
        match self.still.get(&id) {
            Some(still) => still.carrier.clone(),
            None => Carrier::of(&curve_of(self.sketch, plan, id)?),
        }
    }

    /// Whether the geometry at `x` meets the constraints by the check it is taken by.
    fn accepts(&self, x: &[f64]) -> bool {
        self.plan(x).is_some_and(|plan| {
            self.constraints
                .iter()
                .all(|c| self.sketch.is_met(&plan, c) == Some(true))
        })
    }

    /// From `x` by the shortest steps to where every equation is met.
    fn meet(&self, x: &[f64], at: &[Touching]) -> Option<(Vec<f64>, Vec<Touching>)> {
        let worst = |e: &[f64]| e.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        let (mut x, mut at) = (x.to_vec(), at.to_vec());
        for _ in 0..60 {
            let e = self.errors(&x, &at)?;
            if worst(&e) <= MET {
                return self.accepts(&x).then_some((x, at));
            }
            let rates = self.rates(&x, &at, e.len())?;
            let wanted: Vec<f64> = e.iter().map(|v| -v).collect();
            let step = shortest(&rates, &wanted)?;
            // A step past what the geometry can be, or away from it, is cut short.
            let mut part = 1.0;
            x = loop {
                let next: Vec<f64> = x.iter().zip(&step).map(|(a, b)| a + b * part).collect();
                if self
                    .errors(&next, &at)
                    .is_some_and(|n| worst(&n) < worst(&e))
                {
                    break next;
                }
                part /= 2.0;
                if part < 1e-4 {
                    return None;
                }
            };
            at = self.follow(&x, &at)?;
        }
        None
    }

    /// How far the unknowns are from where they were.
    fn moved(&self, x: &[f64]) -> f64 {
        x.iter()
            .zip(&self.start)
            .map(|(a, b)| (a - b).powi(2))
            .sum::<f64>()
            .sqrt()
    }

    /// The nearest solution found from one start, over the places where the curves of the
    /// new constraint may come to touch; other pairs touch where they are nearest to.
    fn solve_from(&self, x: &[f64]) -> Option<Vec<f64>> {
        let mut seeds: Vec<Vec<Touching>> = vec![Vec::new()];
        let plan = self.plan(x)?;
        for (i, e) in self.equations.iter().enumerate() {
            let Equation::Touch(first, second, _) = e else {
                continue;
            };
            let of = |id| self.carrier(&plan, id);
            let places = near_touches(&of(*first)?, &of(*second)?);
            let few = places.iter().take(if i == 0 { TOUCHES } else { 1 });
            seeds = few
                .flat_map(|at| seeds.iter().map(|s| [s.as_slice(), &[*at]].concat()))
                .collect();
        }
        seeds
            .iter()
            .filter_map(|at| self.solve_at(x, at))
            .min_by(|a, b| self.moved(a).total_cmp(&self.moved(b)))
    }

    /// The solution found from one start.
    fn solve_at(&self, x: &[f64], at: &[Touching]) -> Option<Vec<f64>> {
        let near = self
            .nearest(x, at)
            .and_then(|(x, at)| self.meet(&x, &at))
            .map(|(x, _)| x);
        near.or_else(|| {
            let (met, at) = self.meet(x, at)?;
            // From a solution the nearest one is easier to come to.
            let near = self
                .nearest(&met, &at)
                .and_then(|(x, at)| self.meet(&x, &at))
                .map(|(x, _)| x);
            Some(
                near.filter(|x| self.moved(x) < self.moved(&met))
                    .unwrap_or(met),
            )
        })
    }

    /// Starts beside the one where the unknowns are: every free curve turned both ways about
    /// its fixed point or its middle, and every free point shifted both ways.
    fn other_starts(&self) -> Vec<Vec<f64>> {
        let mut out = Vec::new();
        let size = self
            .followers
            .iter()
            .flat_map(|f| f.anchors.iter().map(|a| a.at.distance_to(f.anchors[0].at)))
            .fold(0.0, f64::max)
            .max(1.0);
        let set = |x: &mut [f64], place: usize, to: Point3| {
            let p = &self.places[place];
            (x[p.from], x[p.from + 1]) = (to.x, to.y);
            if p.spatial {
                x[p.from + 2] = to.z;
            }
        };
        let spatial = self.places.iter().any(|p| p.spatial);
        let axes: &[Vector3] = if spatial {
            &[Vector3::Z, Vector3::X, Vector3::Y]
        } else {
            &[Vector3::Z]
        };
        for f in &self.followers {
            let fixed = f.anchors.iter().find(|a| a.place.is_none());
            let about = fixed.map_or_else(
                || {
                    let first = f.anchors[0].at;
                    #[allow(clippy::cast_precision_loss)]
                    let share = 1.0 / f.anchors.len() as f64;
                    let sum = f
                        .anchors
                        .iter()
                        .fold(Vector3::ZERO, |v, a| v + (a.at - first));
                    first + sum * share
                },
                |a| a.at,
            );
            for axis in axes {
                for degrees in [30_f64, -30.0, 75.0, -75.0] {
                    let turn = Matrix4::rotation(degrees.to_radians(), *axis, about);
                    let mut x = self.start.clone();
                    for a in &f.anchors {
                        if let Some(p) = a.place {
                            set(&mut x, p, turn.transform_point(a.at));
                        }
                    }
                    out.push(x);
                }
            }
        }
        for (i, p) in self.places.iter().enumerate() {
            let at = self.position(&self.start, i);
            let ways = [Vector3::X, Vector3::Y, Vector3::Z];
            for way in &ways[..if p.spatial { 3 } else { 2 }] {
                for by in [0.3, -0.3] {
                    let mut x = self.start.clone();
                    set(&mut x, i, at + *way * (size * by));
                    out.push(x);
                }
            }
        }
        out
    }

    /// The unknowns nearest to where they are that meet every equation: from where they are,
    /// or, with `beside`, the nearest found from beside it when that gives no direction.
    fn solve(&self, beside: bool) -> Option<Vec<f64>> {
        self.solve_from(&self.start).or_else(|| {
            self.other_starts()
                .iter()
                .filter(|_| beside)
                .filter_map(|x| self.solve_from(x))
                .min_by(|a, b| self.moved(a).total_cmp(&self.moved(b)))
        })
    }

    /// Whether a solution leaves every line at least half its length.
    fn keeps_lines(&self, x: &[f64]) -> bool {
        self.followers.iter().all(|f| match &f.geometry {
            CurveGeometry::Line(l) => {
                let now = self
                    .anchor(x, &f.anchors[0])
                    .distance_to(self.anchor(x, &f.anchors[1]));
                now >= l.direction().length() / 2.0
            }
            _ => true,
        })
    }
}

/// The shortest vector `x` with `rows·x = wanted`, nearly so where the rows depend on each
/// other.
fn shortest(rows: &[Vec<f64>], wanted: &[f64]) -> Option<Vec<f64>> {
    let n = rows.len();
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let size: f64 = rows.iter().map(|r| dot(r, r)).sum();
    // An error that nothing changes cannot be met from here.
    let still = |row: &[f64]| dot(row, row) < 1e-14;
    if size <= f64::MIN_POSITIVE
        || rows
            .iter()
            .zip(wanted)
            .any(|(row, w)| still(row) && w.abs() > MET)
    {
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
        // In the space each entity lives in, then anywhere. Straight on with the lengths
        // free; if that leads nowhere, or a line would all but vanish, with the lengths as
        // they are; then with them free from other starts.
        let plane = c.entities().iter().all(|id| {
            self.entity_by_id(*id).is_none_or(|e| match e {
                SketchEntity::Curve(c) => c.is2d(),
                SketchEntity::Point(p) => p.is2d(),
                SketchEntity::Text(_) => true,
            })
        });
        let mut short = None;
        let mut found = None;
        for spatial in [false, true] {
            if found.is_some() || (spatial && plane) {
                break;
            }
            for (sized, beside) in [(false, false), (true, true), (false, true)] {
                let Some(problem) = Problem::new(self, c, Setup { spatial, sized }) else {
                    continue;
                };
                let Some(x) = problem.solve(beside) else {
                    continue;
                };
                let keeps = problem.keeps_lines(&x);
                let plan = problem.plan(&x);
                if keeps {
                    found = plan;
                    break;
                }
                short = short.or(plan);
            }
        }
        let mut plan = found.or(short).ok_or(conflict())?;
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

    fn q(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    #[test]
    fn parallel_lines_become_perpendicular_by_turning_the_free_one() {
        for driven in [true, false] {
            for exchanged in [false, true] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let still = fixed_line(&mut s, p(0., 0.), p(4., 0.));
                let l = line(&mut s, p(0., 1.), p(3., 1.));
                let ends = refs(&s, l);
                s.set_is_fixed(ends[0], true).unwrap();
                if driven {
                    s.add_distance_dimension(
                        ends[0],
                        ends[1],
                        crate::DimensionOrientations::Aligned,
                        p(1., 2.),
                        true,
                    )
                    .unwrap();
                }
                let (first, second) = if exchanged { (l, still) } else { (still, l) };
                check("parallel", &mut s, &C::Perpendicular { first, second });
                let end = at(&s, ends[1]);
                assert!(
                    end.distance_to(p(0., 4.)) < 1e-7 || end.distance_to(p(0., -2.)) < 1e-7,
                    "{end:?}"
                );
            }
        }
    }

    #[test]
    fn every_constraint_leaves_its_singular_start() {
        type Kind = fn(EntityId, EntityId) -> C;
        let level = (p(-1., 3.), p(3., 3.));
        let upright = (p(6., -2.), p(6., 2.));
        let through = (p(1., -4.), p(1., 4.));
        // A line from (0, 1) to (3, 1) against a fixed line.
        let lines: [(&str, (Point3, Point3), Kind); 3] = [
            ("perpendicular", level, |a, b| C::Perpendicular {
                first: a,
                second: b,
            }),
            ("parallel", upright, |a, b| C::Parallel {
                first: a,
                second: b,
            }),
            ("collinear", (p(0., -4.), p(0., 4.)), |a, b| C::Collinear {
                first: a,
                second: b,
            }),
        ];
        for held in [0, 1] {
            for exchanged in [false, true] {
                for (name, (a, b), kind) in lines {
                    let mut s = Sketch::new("s", Matrix4::IDENTITY);
                    let l = line(&mut s, p(0., 1.), p(3., 1.));
                    let ends = refs(&s, l);
                    s.set_is_fixed(ends[held], true).unwrap();
                    // Collinear needs the fixed end on the other line.
                    let shift = if name == "collinear" {
                        Vector3::new(at(&s, ends[held]).x, 0., 0.)
                    } else {
                        Vector3::ZERO
                    };
                    let other = fixed_line(&mut s, a + shift, b + shift);
                    let c = if exchanged {
                        kind(other, l)
                    } else {
                        kind(l, other)
                    };
                    check(name, &mut s, &c);
                }
                // A tangent circle whose centre is on the line.
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let l = line(&mut s, p(0., 1.), p(3., 1.));
                let ends = refs(&s, l);
                s.set_is_fixed(ends[held], true).unwrap();
                let round = fixed_circle(&mut s, p(1.5, 1.), 0.4);
                let (first, second) = if exchanged { (round, l) } else { (l, round) };
                check("tangent", &mut s, &C::Tangent { first, second });
            }
            // Level and upright lines turned to the other axis.
            for (to, c) in [
                (
                    p(3., 0.),
                    (|l| C::Vertical { line: l }) as fn(EntityId) -> C,
                ),
                (p(0., 3.), |l| C::Horizontal { line: l }),
            ] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let l = line(&mut s, p(0., 0.), to);
                let ends = refs(&s, l);
                s.set_is_fixed(ends[held], true).unwrap();
                check("axis", &mut s, &c(l));
            }
        }
        // A line's free end at the centre of the circle it goes on, and its fixed line's end
        // mirrored from on the axis.
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 1.), p(3., 1.));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        let round = fixed_circle(&mut s, p(3., 1.), 0.5);
        let c = C::Coincident {
            first: ends[1],
            second: round,
        };
        check("from the centre", &mut s, &c);
        // A line of its free end over the point it goes through.
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 1.), p(3., 1.));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        let behind = fixed_point(&mut s, p(-2., 1.5));
        let c = C::Coincident {
            first: behind,
            second: l,
        };
        check("a point behind", &mut s, &c);
        // Circles of one centre that are to touch: an arc held by an end.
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
            s.set_is_fixed(ends[1], true).unwrap();
            let round = fixed_circle(&mut s, p(0., 0.), 2.);
            let (first, second) = if exchanged {
                (round, arc)
            } else {
                (arc, round)
            };
            check("one centre", &mut s, &C::Tangent { first, second });
        }
        // The line through the centre it is perpendicular to has nothing to do.
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, p(0., 1.), p(3., 1.));
        let _ = through;
        let round = fixed_circle(&mut s, p(1., 1.), 0.5);
        let c = C::Perpendicular {
            first: l,
            second: round,
        };
        check("already met", &mut s, &c);
    }

    #[test]
    fn a_line_in_space_puts_its_middle_on_a_point_by_its_free_end() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let l = line(&mut s, q(1., 0., 1.), q(3., 0.5, 2.));
        let ends = refs(&s, l);
        s.set_is_fixed(ends[0], true).unwrap();
        let middle = fixed_point(&mut s, q(2., 1., 2.));
        s.add_mid_point(Some(middle), Some(l)).unwrap();
        assert!(at(&s, ends[1]).distance_to(q(3., 2., 3.)) < 1e-9);
        assert!(at(&s, ends[0]).distance_to(q(1., 0., 1.)) < 1e-12);
    }

    /// A fixed circle in the plane through `c` with the unit normal `n`.
    fn tilted_circle(s: &mut Sketch, c: Point3, n: Vector3, r: f64) -> EntityId {
        let id = s
            .add_circle_by_center_radius(Some(PointArg::Raw(p(0., 0.))), r)
            .unwrap();
        let turn = Vector3::Z.cross(n);
        let m = Matrix4::from_translation(c - p(0., 0.))
            * Matrix4::rotation(turn.length().atan2(n.z), turn, p(0., 0.));
        let index = s.entity_index(id).unwrap();
        let centre = refs(s, id)[0];
        if let SketchEntity::Curve(curve) = &mut s.entities[index] {
            curve.curve = transform_curve(&curve.curve, &m).unwrap();
        }
        let index = s.entity_index(centre).unwrap();
        if let SketchEntity::Point(point) = &mut s.entities[index] {
            point.point = c;
        }
        s.set_is_fixed(id, true).unwrap();
        id
    }

    #[test]
    fn every_constraint_holds_in_space_with_one_end_fixed() {
        type Kind = fn(EntityId, EntityId) -> C;
        type Other = fn(&mut Sketch, Point3, Point3) -> EntityId;
        let a_line: Other = |s, _, _| fixed_line(s, q(-2., 3., 4.), q(1., 4., 2.5));
        let through: Other = |s, f, _| fixed_line(s, f + Vector3::new(-2., 3., 1.), f);
        let a_point: Other = |s, _, _| fixed_point(s, q(2., 1.5, 2.2));
        // A circle whose plane holds the fixed end, for a line that must lie in the plane.
        let around: Other = |s, f, _| {
            let n = Vector3::new(1., 2., 2.).normalized();
            let side = n.cross(Vector3::X).normalized();
            tilted_circle(s, f + side * 2., n, 0.6)
        };
        let apart: Other = |s, _, _| {
            let n = Vector3::new(1., 2., 2.).normalized();
            tilted_circle(s, q(2., 2.5, 3.), n, 0.6)
        };
        let kinds: [(&str, Other, bool, bool, Kind); 13] = [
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
            ("through a centre", apart, false, false, |a, b| {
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
            ("tangent", around, false, true, |a, b| C::Tangent {
                first: a,
                second: b,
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
            ("end on a circle", apart, true, false, |a, b| {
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
        // A line in space, and one on the plane against the same things off it.
        for line_z in [[1., 2.], [0., 0.]] {
            for (name, other, by_end, both, kind) in kinds {
                for held in [0, 1] {
                    for exchanged in [false, true] {
                        if exchanged && !both {
                            continue;
                        }
                        let mut s = Sketch::new("s", Matrix4::IDENTITY);
                        let l = line(&mut s, q(0.2, 0.1, line_z[0]), q(3., 0.5, line_z[1]));
                        let ends = refs(&s, l);
                        s.set_is_fixed(ends[held], true).unwrap();
                        let (f, e) = (at(&s, ends[held]), at(&s, ends[1 - held]));
                        let b = other(&mut s, f, e);
                        let a = if by_end { ends[1 - held] } else { l };
                        let c = if exchanged { kind(b, a) } else { kind(a, b) };
                        check(&format!("{name}, {line_z:?}, {held}"), &mut s, &c);
                    }
                }
            }
        }
        for held in [0, 1] {
            // Along an axis, from a slant and from across it.
            for to in [q(3., 2.5, 2.), q(0.2, 3., 1.), q(3., 0.1, 1.)] {
                for level in [true, false] {
                    let mut s = Sketch::new("s", Matrix4::IDENTITY);
                    let l = line(&mut s, q(0.2, 0.1, 1.), to);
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
            // Perpendicular from parallel, and parallel from perpendicular.
            for (to, parallel) in [(q(3., 0., 3.), false), (q(-3., 5., 3.), true)] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let l = line(&mut s, q(0., 1., 1.), q(3., 1., 4.));
                let ends = refs(&s, l);
                s.set_is_fixed(ends[held], true).unwrap();
                let other = fixed_line(&mut s, q(0., 5., 0.), q(0., 5., 0.) + (to - q(0., 0., 0.)));
                let other = if parallel {
                    other
                } else {
                    fixed_line(&mut s, q(0., 7., 0.), q(3., 7., 3.))
                };
                let c = if parallel {
                    C::Parallel {
                        first: l,
                        second: other,
                    }
                } else {
                    C::Perpendicular {
                        first: l,
                        second: other,
                    }
                };
                check("singular in space", &mut s, &c);
            }
            // Mirrored across the sketch's Y axis: the height stays.
            for points in [false, true] {
                let mut s = Sketch::new("s", Matrix4::IDENTITY);
                let axis = fixed_line(&mut s, p(0., -5.), p(0., 5.));
                let l = line(&mut s, q(1., 1., 1.), q(3., 0.5, 2.));
                let ends = refs(&s, l);
                s.set_is_fixed(ends[held], true).unwrap();
                let f = at(&s, ends[held]);
                let (first, second) = if points {
                    (ends[1 - held], fixed_point(&mut s, q(-2., 2., 3.)))
                } else {
                    (l, fixed_line(&mut s, q(-f.x, f.y, f.z), q(-2., 2., 3.)))
                };
                let c = C::Symmetry {
                    first,
                    second,
                    line: axis,
                };
                check("mirrored in space", &mut s, &c);
            }
        }
        // An arc off the plane, held by a point, against a circle in its own plane and, for
        // the kinds that do not need one plane, in another.
        for held in [0, 1, 2] {
            for (name, flat, kind) in [
                (
                    "concentric",
                    false,
                    (|a, b| C::Concentric {
                        first: a,
                        second: b,
                    }) as Kind,
                ),
                ("equal radius", false, |a, b| C::Equal {
                    first: a,
                    second: b,
                }),
                ("tangent arc", true, |a, b| C::Tangent {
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
                            Some(PointArg::Raw(q(0., 0., 1.5))),
                            Some(PointArg::Raw(q(1., 0., 1.5))),
                            1.2,
                        )
                        .unwrap();
                    let ends = refs(&s, arc);
                    s.set_is_fixed(ends[held], true).unwrap();
                    let n = if flat {
                        Vector3::Z
                    } else {
                        Vector3::new(1., 2., 2.).normalized()
                    };
                    let z = if flat { 1.5 } else { 2.5 };
                    let b = tilted_circle(&mut s, q(0.4, 2.2, z), n, 0.8);
                    let c = if exchanged {
                        kind(b, arc)
                    } else {
                        kind(arc, b)
                    };
                    check(&format!("{name} in space, {held}"), &mut s, &c);
                }
            }
        }
        // A spline in space takes a fixed line's curvature, its far end held.
        for exchanged in [false, true] {
            let mut s = Sketch::new("s", Matrix4::IDENTITY);
            let l = fixed_line(&mut s, q(-3., 0., 0.), q(0., 0., 1.));
            let points = [q(0., 0., 1.), q(1., 2., 2.), q(3., 1., 4.)]
                .map(crate::creators::SplinePointArg::Raw);
            let sp = s.add_fitted_spline(&points).unwrap();
            let far = refs(&s, sp)[2];
            s.set_is_fixed(far, true).unwrap();
            let (first, second) = if exchanged { (l, sp) } else { (sp, l) };
            check("smooth in space", &mut s, &C::Smooth { first, second });
        }
    }
}
