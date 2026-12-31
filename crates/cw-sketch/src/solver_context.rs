//! The sketch's solver context: the sketch's geometry, geometric constraints and driving
//! dimensions put into one solver system through the sketch's solver interface, the
//! least-motion solve of a new or changed dimension, and the solved geometry written back.
//!
//! Every point is a body; points tied by a point-point coincident constraint share one
//! body. A line is a body along its direction whose end points are held on it (a distance
//! of zero from the line). A circle is a body with a variable radius; its centre point is
//! the circle's own body. A rim point body, which only translates, is held on the circle
//! at least 1e-5 from its centre; it starts at the centre plus the radius along X. A
//! diameter or radius dimension is the distance from the rim point to the centre.
//!
//! Before the system is built, the circles whose radius is already decided are found
//! (they are constant): a circle with a driving diameter or radius dimension (the new
//! dimension aside) takes the dimension's radius, and a circle equal to a constant circle
//! takes that circle's radius, and so on through every equality. A radius that has to
//! change but cannot (the circle is fixed, or the step already changed it) makes the
//! sketch fail to solve. A constant circle is a body without a variable radius or rim
//! point; an equality between constant circles and a dimension on one put nothing into
//! the system, and a new dimension on one fails to solve. The radii the step sets are
//! written back with the solved geometry. The point tolerance of the step is the global
//! equal-point tolerance. The step also knows a circle whose radius a point on it and
//! a linear dimension decide; the context declines a point held on a circle, so that
//! case does not arise here.
//!
//! The sketch axes are grounded bodies, made once per direction;
//! a horizontal or vertical constraint keeps a line parallel to one. A horizontal or
//! vertical distance measures from a point to the line through the other point along the
//! other axis: that line is carried by a helper body through the point, kept parallel to
//! the axis.
//!
//! A sketch holding geometry, constraints or dimensions the context cannot put into the
//! system has no context ([`Sketch::solver_context`] returns `None`).

use std::collections::BTreeMap;

use cw_math::{Matrix4, Point3, Tolerance, Vector3};
use cw_solver::constraints::DistanceMode;
use cw_solver::interface::{SketchSolverInterface, SolveOutcome};

use crate::constraints::GeometricConstraint;
use crate::dimension_form::ConstraintGraph;
use crate::dimensions::{DimensionId, DimensionKind, DimensionOrientations};
use crate::edit_plan::EditPlan;
use crate::entity::{CurveGeometry, EntityId, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::{Sketch, scale_about_point, transform_curve};

type Xy = (f64, f64);

fn xy(p: Point3) -> Xy {
    (p.x, p.y)
}

/// The sense direction `b` turns from `a` now: −1 clockwise, else 1 (also when they are
/// parallel), the sign a directed angle between them is given.
fn turn_sign(a: Xy, b: Xy) -> f64 {
    if a.0 * b.1 - a.1 * b.0 >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// What a sketch entity is in the solver.
#[derive(Clone, Copy, Debug)]
enum Solver {
    /// A point: its body and its offset in that body's frame.
    Point { body: usize, local: Xy },
    /// A line body and the line's direction in that body's frame.
    Line { body: usize, dir: Xy },
    /// A circle body, with its rim point body when the radius is variable.
    Circle { body: usize, rim: Option<usize> },
}

/// Two points closer than this are one point (an aligned dimension shorter than this
/// stays a point-point distance).
const EQUAL_POINT: f64 = 1e-10;

/// The least distance of a circle's rim point from its centre.
const RIM_GAP: f64 = 1e-5;

/// Why the context's step on constant circles cannot go on.
fn failed() -> SketchError {
    SketchError::InvalidGeometry("failed_to_solve")
}

/// The sketch put into a solver system.
pub(crate) struct SolverContext {
    iface: SketchSolverInterface,
    geometry: BTreeMap<EntityId, Solver>,
    /// Grounded axis bodies by direction.
    axes: Vec<(Xy, usize)>,
    /// Axis helper bodies by point and axis (0 along X, 1 along Y).
    helpers: BTreeMap<(EntityId, u8), usize>,
    /// The constraint handle of each driving dimension in the system, with the sign its
    /// value takes in the constraint (a signed distance keeps the current side).
    dimensions: BTreeMap<DimensionId, (usize, f64)>,
    /// The constant circles and their radii.
    constant: BTreeMap<EntityId, f64>,
}

/// The error of a solve outcome, `None` when solved.
fn outcome_error(outcome: SolveOutcome) -> Option<SketchError> {
    match outcome {
        SolveOutcome::Solved => None,
        SolveOutcome::OverConstrained => Some(SketchError::InvalidGeometry("over_constrained")),
        SolveOutcome::Failed(_) => Some(SketchError::InvalidGeometry("failed_to_solve")),
    }
}

impl SolverContext {
    fn point(&self, id: EntityId) -> Option<(usize, Xy)> {
        match self.geometry.get(&id)? {
            Solver::Point { body, local } => Some((*body, *local)),
            _ => None,
        }
    }

    fn body(&self, id: EntityId) -> Option<usize> {
        match self.geometry.get(&id)? {
            Solver::Line { body, .. } | Solver::Circle { body, .. } => Some(*body),
            Solver::Point { body, .. } => Some(*body),
        }
    }

    /// The point `id` where the system has it now.
    fn point_now(&self, id: EntityId) -> Option<Xy> {
        let (body, local) = self.point(id)?;
        self.iface.global_point(body, local).ok()
    }

    /// The grounded axis body along `dir`, made on first use.
    fn axis(&mut self, dir: Xy) -> Option<usize> {
        if let Some((_, b)) = self
            .axes
            .iter()
            .find(|(d, _)| (d.0 - dir.0).abs() <= 1e-12 && (d.1 - dir.1).abs() <= 1e-12)
        {
            return Some(*b);
        }
        let b = self.iface.create_rbody((0.0, 0.0), 0.0);
        self.iface.ground(b).ok()?;
        self.axes.push((dir, b));
        Some(b)
    }

    /// The helper body of point `id` along axis `axis` (0: X, 1: Y): a line through the
    /// point kept parallel to that axis, made on first use.
    fn helper(&mut self, id: EntityId, axis: u8) -> Option<usize> {
        if let Some(b) = self.helpers.get(&(id, axis)) {
            return Some(*b);
        }
        let at = self.point_now(id)?;
        let (pb, _) = self.point(id)?;
        let dir = if axis == 0 { (1.0, 0.0) } else { (0.0, 1.0) };
        let h = self.iface.create_rbody(at, 0.0);
        let a = self.axis(dir)?;
        self.iface.ang_vec_vec(h, dir, a, dir, 2, 0.0, 0).ok()?;
        self.iface.dist_pt_ln(pb, at, h, at, dir, 0.0).ok()?;
        self.helpers.insert((id, axis), h);
        Some(h)
    }

    /// Line `id` as a point on it and its direction, where the system has it now.
    fn line_now(&self, sketch: &Sketch, id: EntityId) -> Option<(Xy, Xy)> {
        let body = self.body(id)?;
        let Some(SketchEntity::Curve(curve)) = sketch.entity_by_id(id) else {
            return None;
        };
        let Some(Solver::Line { dir, .. }) = self.geometry.get(&id) else {
            return None;
        };
        let start = self.point_now(*curve.point_refs().first()?)?;
        let (_, _, a) = self.iface.body_pose(body).ok()?;
        let (s, c) = a.sin_cos();
        Some((start, (c * dir.0 - s * dir.1, s * dir.0 + c * dir.1)))
    }

    /// Add the constraint of the driving dimension `kind` (value `value`) to the system.
    /// Returns the handle and the sign the value takes in it (`Some(None)` for a
    /// dimension on a constant circle, which puts nothing into the system), or `None`
    /// when the context cannot express the dimension.
    fn add_dimension(
        &mut self,
        sketch: &Sketch,
        kind: &DimensionKind,
        value: f64,
    ) -> Option<Option<(usize, f64)>> {
        if let DimensionKind::Diameter { entity } | DimensionKind::Radial { entity } = kind {
            let Some(Solver::Circle { body, rim }) = self.geometry.get(entity).copied() else {
                return None;
            };
            let Some(rim) = rim else {
                return Some(None);
            };
            let radius = if matches!(kind, DimensionKind::Diameter { .. }) {
                value.abs() * 0.5
            } else {
                value.abs()
            };
            let at = self.iface.global_point(rim, (0.0, 0.0)).ok()?;
            let centre = self.iface.global_point(body, (0.0, 0.0)).ok()?;
            return self
                .iface
                .dist_pt_pt(rim, at, body, centre, radius, false)
                .ok()
                .map(|h| Some((h, 1.0)));
        }
        self.add_plain_dimension(sketch, kind, value).map(Some)
    }

    /// [`Self::add_dimension`] for the dimensions other than diameters and radii.
    ///
    /// A horizontal or vertical dimension is a signed distance from the first point to
    /// a helper line through the second point along the other axis. An aligned
    /// dimension is a point-point distance, unless it is longer than
    /// [`EQUAL_POINT`] and the points lie on a common line whose direction is held (see
    /// [`ConstraintGraph::fix_direction`]): then a helper line through the second point
    /// is held at a quarter turn (−π/2) to that line, and the dimension is the signed
    /// distance from the first point to the helper. A signed distance takes the sign of
    /// the side the first point is on now (positive on the left of the helper).
    fn add_plain_dimension(
        &mut self,
        sketch: &Sketch,
        kind: &DimensionKind,
        value: f64,
    ) -> Option<(usize, f64)> {
        match kind {
            DimensionKind::Linear {
                entity_one,
                entity_two,
                orientation,
            } => {
                let (b1, _) = self.point(*entity_one)?;
                let p1 = self.point_now(*entity_one)?;
                let p2 = self.point_now(*entity_two)?;
                // The sign of `p1`'s side of the line through `p2` along `dir`.
                let side = |dir: Xy| {
                    let left = (-dir.1, dir.0);
                    if (p1.0 - p2.0) * left.0 + (p1.1 - p2.1) * left.1 < 0.0 {
                        -1.0
                    } else {
                        1.0
                    }
                };
                let (h, dir) = match orientation {
                    DimensionOrientations::Aligned => {
                        let (b2, _) = self.point(*entity_two)?;
                        let common = (value.abs() > EQUAL_POINT)
                            .then(|| {
                                ConstraintGraph::new(sketch).fix_direction(*entity_one, *entity_two)
                            })
                            .flatten();
                        let Some(line) = common else {
                            let h = self.iface.dist_pt_pt(b1, p1, b2, p2, value, false).ok()?;
                            return Some((h, 1.0));
                        };
                        let lb = self.body(line)?;
                        let (_, ld) = self.line_now(sketch, line)?;
                        let dir = (ld.1, -ld.0);
                        let h = self.iface.create_rbody((0.0, 0.0), 0.0);
                        self.iface.dist_pt_ln(b2, p2, h, p2, dir, 0.0).ok()?;
                        self.iface
                            .ang_vec_vec(lb, ld, h, dir, 3, -std::f64::consts::FRAC_PI_2, 0)
                            .ok()?;
                        (h, dir)
                    }
                    DimensionOrientations::Horizontal => (self.helper(*entity_two, 1)?, (0.0, 1.0)),
                    DimensionOrientations::Vertical => (self.helper(*entity_two, 0)?, (1.0, 0.0)),
                };
                let sign = side(dir);
                self.iface
                    .signed_dist_pt_ln(b1, p1, h, p2, dir, sign * value.abs())
                    .ok()
                    .map(|c| (c, sign))
            }
            DimensionKind::Angular {
                line_one,
                line_two,
                supplementary,
            } => {
                let (_, d1) = self.line_now(sketch, *line_one)?;
                let (_, d2) = self.line_now(sketch, *line_two)?;
                let b1 = self.body(*line_one)?;
                let b2 = self.body(*line_two)?;
                let d1 = if *supplementary { (-d1.0, -d1.1) } else { d1 };
                // A directed angle in the sense the lines turn now (counter-clockwise when
                // they are parallel); a changed value keeps that sense.
                let sign = turn_sign(d1, d2);
                self.iface
                    .ang_vec_vec(b1, d1, b2, d2, 3, value.abs() * sign, 0)
                    .ok()
                    .map(|c| (c, sign))
            }
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                supplementary,
            } => {
                // The angle between helper lines through the vertex and each other point.
                let (vb, _) = self.point(*vertex)?;
                let v = self.point_now(*vertex)?;
                let mut ray = |id: EntityId| {
                    let (b, _) = self.point(id)?;
                    let p = self.point_now(id)?;
                    let (dx, dy) = (p.0 - v.0, p.1 - v.1);
                    let l = dx.hypot(dy);
                    let dir = (l > EQUAL_POINT).then_some((dx / l, dy / l))?;
                    let h = self.iface.create_rbody(v, 0.0);
                    self.iface.dist_pt_ln(vb, v, h, v, dir, 0.0).ok()?;
                    self.iface.dist_pt_ln(b, p, h, v, dir, 0.0).ok()?;
                    Some((h, dir))
                };
                let (h1, d1) = ray(*first)?;
                let (h2, d2) = ray(*second)?;
                let d1 = if *supplementary { (-d1.0, -d1.1) } else { d1 };
                let sign = turn_sign(d1, d2);
                self.iface
                    .ang_vec_vec(h1, d1, h2, d2, 3, value.abs() * sign, 0)
                    .ok()
                    .map(|c| (c, sign))
            }
            _ => None,
        }
    }

    /// Add the geometric constraint `c` (other than a point-point coincidence, which
    /// shares a body). `None` when the context cannot express it.
    fn add_constraint(&mut self, sketch: &Sketch, c: &GeometricConstraint) -> Option<()> {
        match c {
            GeometricConstraint::Horizontal { line } | GeometricConstraint::Vertical { line } => {
                let dir = if matches!(c, GeometricConstraint::Horizontal { .. }) {
                    (1.0, 0.0)
                } else {
                    (0.0, 1.0)
                };
                let (_, d) = self.line_now(sketch, *line)?;
                let b = self.body(*line)?;
                let a = self.axis(dir)?;
                self.iface.ang_vec_vec(b, d, a, dir, 2, 0.0, 0).ok()?;
            }
            GeometricConstraint::Parallel { first, second }
            | GeometricConstraint::Perpendicular { first, second } => {
                let (_, d1) = self.line_now(sketch, *first)?;
                let (_, d2) = self.line_now(sketch, *second)?;
                // Parallel: either sense at zero. Perpendicular: a directed angle of −π/2,
                // the second line's direction taken against its sense when the lines now
                // turn counter-clockwise (or are parallel), so the lines stay where they are.
                let (ty, value, d2) = if matches!(c, GeometricConstraint::Parallel { .. }) {
                    (2, 0.0, d2)
                } else if turn_sign(d1, d2) > 0.0 {
                    (3, -std::f64::consts::FRAC_PI_2, (-d2.0, -d2.1))
                } else {
                    (3, -std::f64::consts::FRAC_PI_2, d2)
                };
                let (b1, b2) = (self.body(*first)?, self.body(*second)?);
                self.iface.ang_vec_vec(b1, d1, b2, d2, ty, value, 0).ok()?;
            }
            GeometricConstraint::Coincident { first, second } => match self.geometry.get(second)? {
                Solver::Point { .. } => {
                    // Coincident points share a body, except a circle's centre, which is
                    // the circle's own body: tie the two bodies at the point.
                    let (a, _) = self.point(*first)?;
                    let (b, _) = self.point(*second)?;
                    if a != b {
                        let p = self.point_now(*first)?;
                        let q = self.point_now(*second)?;
                        self.iface.dist_pt_pt(a, p, b, q, 0.0, false).ok()?;
                    }
                }
                Solver::Line { .. } => {
                    let (pb, _) = self.point(*first)?;
                    let p = self.point_now(*first)?;
                    let (on, d) = self.line_now(sketch, *second)?;
                    let lb = self.body(*second)?;
                    self.iface.dist_pt_ln(pb, p, lb, on, d, 0.0).ok()?;
                }
                Solver::Circle { .. } => return None,
            },
            GeometricConstraint::Equal { first, second } => {
                match (self.geometry.get(first)?, self.geometry.get(second)?) {
                    (Solver::Circle { body: a, rim: ra }, Solver::Circle { body: b, rim: rb }) => {
                        // Equal constant circles already share their radius.
                        if ra.is_some() || rb.is_some() {
                            let (a, b) = (*a, *b);
                            self.iface.equal_cir_cir(a, b).ok()?;
                        }
                    }
                    _ => return None,
                }
            }
            _ => return None,
        }
        Some(())
    }

    /// What the solver's body freedom analysis (the full one, with probe solves) settles,
    /// by sketch entity:
    ///
    /// - a point when its body cannot translate, and cannot turn either unless the point
    ///   sits on the body's origin;
    /// - a line when both its end points are settled (the line's own body keeps the
    ///   slide along itself, which moves nothing);
    /// - a circle when its body cannot translate (its turn moves nothing) and its radius
    ///   is decided (a constant circle).
    ///
    /// `None` when the analysis fails or runs out of probes before settling every body.
    pub(crate) fn determined_entities(
        &mut self,
        sketch: &Sketch,
    ) -> Option<BTreeMap<EntityId, bool>> {
        // Each line body that is not fixed is pinned to its start point for the analysis:
        // its slide along itself moves nothing and must not leave what hangs on it
        // unsettled. A fixed line's body is grounded and has no slide.
        let lines: Vec<(usize, EntityId)> = self
            .geometry
            .iter()
            .filter_map(|(id, g)| match (g, sketch.entity_by_id(*id)) {
                (Solver::Line { body, .. }, Some(SketchEntity::Curve(c))) if !c.is_fixed() => {
                    c.point_refs().first().map(|s| (*body, *s))
                }
                _ => None,
            })
            .collect();
        for (line_body, start) in lines {
            let (pb, _) = self.point(start)?;
            let at = self.point_now(start)?;
            self.iface
                .dist_pt_pt(line_body, at, pb, at, 0.0, false)
                .ok()?;
        }
        self.iface.initialize();
        let report = self.iface.system_mut().body_freedom_report(false).ok()?;
        if report.status != cw_solver::ConstraintStatus::Solved {
            return None;
        }
        let body = |b: usize| report.bodies.iter().find(|s| s.body == b);
        let mut settled: BTreeMap<EntityId, bool> = BTreeMap::new();
        for (id, g) in &self.geometry {
            match g {
                Solver::Point { body: b, local } => {
                    let still = body(*b).is_some_and(|s| {
                        s.translation_dof == 0
                            && (s.rotation_dof == 0 || (local.0 == 0.0 && local.1 == 0.0))
                    });
                    settled.insert(*id, still);
                }
                Solver::Circle { body: b, .. } => {
                    let still = body(*b).is_some_and(|s| s.translation_dof == 0);
                    settled.insert(*id, still && self.constant.contains_key(id));
                }
                Solver::Line { .. } => {}
            }
        }
        for (id, g) in &self.geometry {
            if let Solver::Line { .. } = g {
                let still = match sketch.entity_by_id(*id) {
                    Some(SketchEntity::Curve(c)) => c
                        .point_refs()
                        .iter()
                        .all(|e| settled.get(e).copied().unwrap_or(false)),
                    _ => false,
                };
                settled.insert(*id, still);
            }
        }
        Some(settled)
    }

    /// Move the new or changed constraint `handle` in. On success the solved geometry is
    /// written back to `sketch`.
    fn solve(&mut self, sketch: &mut Sketch, handle: usize) -> Result<(), SketchError> {
        let outcome = self
            .iface
            .solve_new(handle)
            .map_err(|_| SketchError::InvalidGeometry("failed_to_solve"))?;
        if let Some(e) = outcome_error(outcome) {
            return Err(e);
        }
        self.write_back(sketch)
    }

    /// Write the system's geometry back to the sketch.
    fn write_back(&self, sketch: &mut Sketch) -> Result<(), SketchError> {
        let mut plan = EditPlan::default();
        let z = |id: EntityId, s: &Sketch| match s.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => p.geometry().z,
            _ => 0.0,
        };
        let mut points: Vec<(EntityId, Point3)> = Vec::new();
        for (id, g) in &self.geometry {
            if let Solver::Point { .. } = g {
                let (x, y) = self
                    .point_now(*id)
                    .ok_or(SketchError::InvalidGeometry("failed_to_solve"))?;
                points.push((*id, Point3::new(x, y, z(*id, sketch))));
            }
        }
        for (id, at) in &points {
            if let Some(SketchEntity::Point(p)) = sketch.entity_by_id(*id)
                && p.geometry().distance_to(*at) > 0.0
            {
                plan.move_point(sketch, *id, *at)?;
            }
        }
        let at = |id: EntityId| points.iter().find(|(p, _)| *p == id).map(|(_, q)| *q);
        for (id, g) in &self.geometry {
            let Some(SketchEntity::Curve(curve)) = sketch.entity_by_id(*id) else {
                continue;
            };
            let mut c = curve.clone();
            match g {
                Solver::Line { .. } => {
                    let [s, e] = curve.point_refs() else {
                        continue;
                    };
                    let (Some(s), Some(e)) = (at(*s), at(*e)) else {
                        continue;
                    };
                    c.curve = CurveGeometry::Line(SketchLine::new(s, e));
                }
                Solver::Circle { body, .. } => {
                    let CurveGeometry::Circle(k) = &curve.curve else {
                        continue;
                    };
                    let (x, y, _) = self
                        .iface
                        .body_pose(*body)
                        .map_err(|_| SketchError::InvalidGeometry("failed_to_solve"))?;
                    let r = match self.constant.get(id) {
                        Some(r) => *r,
                        None => self.iface.radius(*body).unwrap_or(k.radius()),
                    };
                    let old = k.center();
                    let scaled = scale_about_point(old, r / k.radius());
                    let moved = Matrix4::from_translation(Vector3::new(x - old.x, y - old.y, 0.0));
                    c.curve = transform_curve(&curve.curve, &(moved * scaled))?;
                }
                Solver::Point { .. } => continue,
            }
            plan.set(SketchEntity::Curve(c));
        }
        sketch.commit_plan(plan);
        Ok(())
    }
}

impl Sketch {
    /// The radius of circle `id`, `None` when it is not a circle.
    fn circle_radius(&self, id: EntityId) -> Option<(f64, bool)> {
        match self.entity_by_id(id)? {
            SketchEntity::Curve(c) => match &c.curve {
                CurveGeometry::Circle(k) => Some((k.radius(), c.is_fixed())),
                _ => None,
            },
            _ => None,
        }
    }

    /// The constant circles and their radii (see the module docs), leaving the driving
    /// dimension `except` out and reading dimension `value.0` at `value.1`. Fails to
    /// solve when a radius that has to change cannot.
    fn constant_circles(
        &self,
        except: Option<DimensionId>,
        value: Option<(DimensionId, f64)>,
    ) -> Result<BTreeMap<EntityId, f64>, SketchError> {
        let tol = Tolerance::GLOBAL.equal_point;
        let mut radius: BTreeMap<EntityId, f64> = BTreeMap::new();
        let mut changed: Vec<EntityId> = Vec::new();
        let mut constant: Vec<EntityId> = Vec::new();
        // The radius circle `id` has now (after the changes so far) and whether it is fixed.
        let now = |radius: &BTreeMap<EntityId, f64>, id: EntityId| {
            self.circle_radius(id)
                .map(|(r, fixed)| (radius.get(&id).copied().unwrap_or(r), fixed))
        };
        // Set circle `id` to `target`: an error when it must change but cannot.
        let mut set = |radius: &mut BTreeMap<EntityId, f64>,
                       id: EntityId,
                       target: f64|
         -> Result<(), SketchError> {
            let Some((r, fixed)) = now(radius, id) else {
                return Ok(());
            };
            if (r - target).abs() >= tol {
                if fixed || changed.contains(&id) {
                    return Err(failed());
                }
                changed.push(id);
                radius.insert(id, target);
            }
            Ok(())
        };
        for d in &self.dimensions {
            if !d.is_driving || Some(d.id) == except {
                continue;
            }
            let (DimensionKind::Diameter { entity } | DimensionKind::Radial { entity }) = &d.kind
            else {
                continue;
            };
            if self.circle_radius(*entity).is_none() {
                continue;
            }
            let v = match value {
                Some((id, v)) if id == d.id => v,
                _ => d.value,
            };
            let target = if matches!(d.kind, DimensionKind::Diameter { .. }) {
                v.abs() * 0.5
            } else {
                v.abs()
            };
            set(&mut radius, *entity, target)?;
            if !constant.contains(entity) {
                constant.push(*entity);
            }
        }
        // Through every equality: a group of equal circles with a constant member takes
        // that member's radius.
        loop {
            let mut grew = false;
            for c in &self.constraints {
                let GeometricConstraint::Equal { first, second } = c else {
                    continue;
                };
                let group = [*first, *second];
                if group.iter().any(|g| self.circle_radius(*g).is_none())
                    || group.iter().all(|g| constant.contains(g))
                {
                    continue;
                }
                let Some(lead) = group.iter().find(|g| constant.contains(g)) else {
                    continue;
                };
                let Some((target, _)) = now(&radius, *lead) else {
                    continue;
                };
                for g in group {
                    set(&mut radius, g, target)?;
                    if !constant.contains(&g) {
                        constant.push(g);
                        grew = true;
                    }
                }
            }
            if !grew {
                break;
            }
        }
        Ok(constant
            .into_iter()
            .filter_map(|id| now(&radius, id).map(|(r, _)| (id, r)))
            .collect())
    }

    /// Whether the sketch, solved with a new constraint on `extra` (the geometry of a
    /// dimension being added; empty otherwise), is solved by the 3D solver rather than the
    /// 2D one. The solve is 3D when some geometry in it is off the sketch plane (fails its
    /// `is2D` test). Fixed geometry is left out of that test unless constraints reach it:
    /// the geometry the solve's constraints and driving dimensions name, and everything
    /// joined to it through further constraints or through a curve's own end and centre
    /// points, counts; a fixed curve or point that nothing reaches does not.
    pub(crate) fn solves_in_3d(&self, except: Option<DimensionId>, extra: &[EntityId]) -> bool {
        let mut groups: Vec<Vec<EntityId>> = self
            .constraints
            .iter()
            .map(GeometricConstraint::entities)
            .collect();
        groups.extend(
            self.dimensions
                .iter()
                .filter(|d| d.is_driving && Some(d.id) != except)
                .map(|d| crate::dimensions::geometries(&d.kind)),
        );
        if !extra.is_empty() {
            groups.push(extra.to_vec());
        }
        let mut reached: std::collections::BTreeSet<EntityId> =
            groups.iter().flatten().copied().collect();
        // A curve and its own points are joined.
        for e in &self.entities {
            if let SketchEntity::Curve(c) = e {
                let mut g = vec![c.id()];
                g.extend_from_slice(c.point_refs());
                groups.push(g);
            }
        }
        loop {
            let before = reached.len();
            for g in &groups {
                if g.iter().any(|id| reached.contains(id)) {
                    reached.extend(g.iter().copied());
                }
            }
            if reached.len() == before {
                break;
            }
        }
        self.entities
            .iter()
            .filter(|e| !e.is_fixed() || reached.contains(&e.id()))
            .any(|e| !e.is2d())
    }

    /// The sketch in a solver system, without the driving dimension `except` and with
    /// dimension `value.0` read at `value.1`; `None` when it holds something the context
    /// cannot express, an error when the sketch fails to solve before the system is
    /// built. A sketch the 3D solver solves ([`Self::solves_in_3d`], with a new
    /// dimension on `extra`) has no context: the context is the 2D solver's.
    pub(crate) fn solver_context(
        &self,
        except: Option<DimensionId>,
        value: Option<(DimensionId, f64)>,
        extra: &[EntityId],
    ) -> Option<Result<SolverContext, SketchError>> {
        if self.solves_in_3d(except, extra) {
            return None;
        }
        let constant = match self.constant_circles(except, value) {
            Ok(c) => c,
            Err(e) => return Some(Err(e)),
        };
        self.build_context(except, constant).map(Ok)
    }

    /// [`Self::solver_context`] once the constant circles are known.
    fn build_context(
        &self,
        except: Option<DimensionId>,
        constant: BTreeMap<EntityId, f64>,
    ) -> Option<SolverContext> {
        let mut ctx = SolverContext {
            iface: SketchSolverInterface::new(),
            geometry: BTreeMap::new(),
            axes: Vec::new(),
            helpers: BTreeMap::new(),
            dimensions: BTreeMap::new(),
            constant,
        };
        // Points tied by a point-point coincidence share a body.
        let mut share: BTreeMap<EntityId, EntityId> = BTreeMap::new();
        fn root(share: &BTreeMap<EntityId, EntityId>, mut id: EntityId) -> EntityId {
            while let Some(n) = share.get(&id) {
                id = *n;
            }
            id
        }
        let is_point = |id: EntityId| matches!(self.entity_by_id(id), Some(SketchEntity::Point(_)));
        for c in &self.constraints {
            if let GeometricConstraint::Coincident { first, second } = c
                && is_point(*first)
                && is_point(*second)
            {
                let (a, b) = (root(&share, *first), root(&share, *second));
                if a != b {
                    share.insert(b, a);
                }
            }
        }
        // Circles first: their centre points are the circle bodies.
        for e in &self.entities {
            if let SketchEntity::Curve(c) = e {
                match &c.curve {
                    CurveGeometry::Line(_) => {}
                    CurveGeometry::Circle(k) => {
                        let centre = xy(k.center());
                        let (body, rim) = if ctx.constant.contains_key(&c.id()) {
                            let body = ctx.iface.create_rbody(centre, 0.0);
                            if c.is_fixed() {
                                ctx.iface.ground(body).ok()?;
                            }
                            (body, None)
                        } else {
                            let body = ctx.iface.variable_circle(centre, k.radius()).ok()?;
                            if c.is_fixed() {
                                ctx.iface.ground(body).ok()?;
                                ctx.iface.set_invariable(body, true).ok()?;
                            }
                            let at = (centre.0 + k.radius(), centre.1);
                            let rim = ctx.iface.create_rbody(at, 0.0);
                            ctx.iface.remove_rotation_freedom(rim).ok()?;
                            ctx.iface.mate_pt_cir(rim, at, body).ok()?;
                            let gap = ctx
                                .iface
                                .dist_pt_pt(rim, at, body, centre, RIM_GAP, false)
                                .ok()?;
                            ctx.iface
                                .set_distance_mode(gap, DistanceMode::AtLeast)
                                .ok()?;
                            (body, Some(rim))
                        };
                        ctx.geometry.insert(c.id(), Solver::Circle { body, rim });
                        // A fixed centre point holds the circle's body in place.
                        if !c.is_fixed()
                            && let Some(centre) = c.point_refs().first()
                            && matches!(
                                self.entity_by_id(*centre),
                                Some(SketchEntity::Point(p)) if p.is_fixed()
                            )
                        {
                            ctx.iface.ground(body).ok()?;
                        }
                        if let Some(centre) = c.point_refs().first() {
                            ctx.geometry.insert(
                                *centre,
                                Solver::Point {
                                    body,
                                    local: (0.0, 0.0),
                                },
                            );
                        }
                    }
                    _ => return None,
                }
            }
        }
        let mut shared_bodies: BTreeMap<EntityId, usize> = BTreeMap::new();
        for e in &self.entities {
            let SketchEntity::Point(p) = e else {
                continue;
            };
            if ctx.geometry.contains_key(&p.id()) {
                continue;
            }
            let r = root(&share, p.id());
            let body = match shared_bodies.get(&r) {
                Some(b) => *b,
                None => {
                    let b = ctx.iface.create_rbody((0.0, 0.0), 0.0);
                    shared_bodies.insert(r, b);
                    b
                }
            };
            if p.is_fixed() {
                ctx.iface.ground(body).ok()?;
            }
            let local = {
                let (x, y, _) = ctx.iface.body_pose(body).ok()?;
                (p.geometry().x - x, p.geometry().y - y)
            };
            ctx.geometry.insert(p.id(), Solver::Point { body, local });
        }
        for e in &self.entities {
            if let SketchEntity::Curve(c) = e
                && let CurveGeometry::Line(l) = &c.curve
            {
                let d = l.direction();
                let body = ctx.iface.create_rbody((0.0, 0.0), 0.0);
                if c.is_fixed() {
                    ctx.iface.ground(body).ok()?;
                }
                let dir = (d.x, d.y);
                ctx.geometry.insert(c.id(), Solver::Line { body, dir });
                for r in c.point_refs() {
                    let (pb, _) = ctx.point(*r)?;
                    if pb != body {
                        let at = ctx.point_now(*r)?;
                        ctx.iface
                            .dist_pt_ln(pb, at, body, xy(l.start()), dir, 0.0)
                            .ok()?;
                    }
                }
            } else if let SketchEntity::Text(_) = e {
                return None;
            }
        }
        for c in &self.constraints {
            ctx.add_constraint(self, c)?;
        }
        for d in &self.dimensions {
            if !d.is_driving || Some(d.id) == except {
                continue;
            }
            if let Some(h) = ctx.add_dimension(self, &d.kind, d.value)? {
                ctx.dimensions.insert(d.id, h);
            }
        }
        // A point body only translates.
        for body in shared_bodies.values() {
            ctx.iface.remove_rotation_freedom(*body).ok()?;
        }
        Some(ctx)
    }

    /// A new driving dimension `kind` at `value` solved into the sketch. `None` when the
    /// sketch has no solver context; otherwise the solve's outcome (the geometry moves on
    /// success, nothing changes on failure).
    pub(crate) fn solve_new_dimension(
        &mut self,
        except: Option<DimensionId>,
        kind: &DimensionKind,
        value: f64,
    ) -> Option<Result<(), SketchError>> {
        let extra = crate::dimensions::geometries(kind);
        let mut ctx = match self.solver_context(except, None, &extra)? {
            Ok(ctx) => ctx,
            Err(e) => return Some(Err(e)),
        };
        // A new dimension on a constant circle puts nothing into the system.
        let Some((h, _)) = ctx.add_dimension(self, kind, value)? else {
            return Some(Err(failed()));
        };
        ctx.iface.initialize();
        Some(ctx.solve(self, h))
    }

    /// The point an angular dimension's two lines share, held in place while the angle's
    /// value changes so that the lines turn about it. The first line's start point is
    /// tried before its end point; `None` for other dimensions and for lines with no
    /// common end point.
    fn angle_vertex(&self, kind: &DimensionKind) -> Option<EntityId> {
        let (line_one, line_two) = match kind {
            DimensionKind::AngularPoints { vertex, .. } => return Some(*vertex),
            DimensionKind::Angular {
                line_one, line_two, ..
            } => (line_one, line_two),
            _ => return None,
        };
        let ends = |id: &EntityId| match self.entity_by_id(*id) {
            Some(SketchEntity::Curve(c)) if matches!(c.curve, CurveGeometry::Line(_)) => {
                match c.point_refs() {
                    [s, e, ..] => Some((*s, *e)),
                    _ => None,
                }
            }
            _ => None,
        };
        let (s1, e1) = ends(line_one)?;
        let (s2, e2) = ends(line_two)?;
        if s1 == s2 || s1 == e2 {
            Some(s1)
        } else if e1 == s2 || e1 == e2 {
            Some(e1)
        } else {
            None
        }
    }

    /// Drags a point, line or circle by `shift` through the solver: what it is tied to
    /// follows. `None` when the sketch has no solver context, false when nothing moves.
    pub(crate) fn drag_by_solver(
        &mut self,
        id: EntityId,
        shift: Vector3,
    ) -> Option<Result<bool, SketchError>> {
        let mut ctx = match self.solver_context(None, None, &[id])? {
            Ok(ctx) => ctx,
            Err(e) => return Some(Err(e)),
        };
        let body = ctx.body(id)?;
        ctx.iface.initialize();
        match ctx.iface.drag(body, (shift.x, shift.y)) {
            Ok(true) => Some(ctx.write_back(self).map(|()| true)),
            Ok(false) => Some(Ok(false)),
            Err(_) => Some(Err(SketchError::InvalidGeometry("failed_to_solve"))),
        }
    }

    /// The driving dimension `id` driven to `value` through the solver. `None` when the
    /// sketch has no solver context. Changing an angle holds the lines' common point.
    pub(crate) fn solve_dimension_value(
        &mut self,
        id: DimensionId,
        value: f64,
    ) -> Option<Result<(), SketchError>> {
        let mut ctx = match self.solver_context(None, Some((id, value)), &[])? {
            Ok(ctx) => ctx,
            Err(e) => return Some(Err(e)),
        };
        ctx.iface.initialize();
        // A dimension on a constant circle is met by the radii the context set.
        let on_constant = self.dimensions.iter().any(|d| {
            d.id == id
                && matches!(
                    &d.kind,
                    DimensionKind::Diameter { entity } | DimensionKind::Radial { entity }
                        if ctx.constant.contains_key(entity)
                )
        });
        if on_constant {
            return Some(ctx.write_back(self));
        }
        let (h, sign) = *ctx.dimensions.get(&id)?;
        if let Some(vertex) = self
            .dimensions
            .iter()
            .find(|d| d.id == id)
            .and_then(|d| self.angle_vertex(&d.kind))
            && let Some((body, _)) = ctx.point(vertex)
            && ctx.iface.ground(body).is_err()
        {
            return Some(Err(SketchError::InvalidGeometry("failed_to_solve")));
        }
        if ctx.iface.change_value(h, sign * value.abs()).is_err() {
            return Some(Err(SketchError::InvalidGeometry("failed_to_solve")));
        }
        Some(ctx.solve(self, h))
    }
}
