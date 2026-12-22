//! Offset constraints: the input, the constraint record and the creation calls.
//!
//! `createOffsetInput(curves, offset)` builds an [`OffsetConstraintInput`]; its setters check
//! each assignment and evaluate the distance at once. [`Sketch::add_offset2`] and
//! [`Sketch::add_two_sides_offset`] apply it; [`Sketch::add_offset`] and [`Sketch::offset`]
//! are the retired forms.
//!
//! The chain and its side:
//! - the input curves form one chain in the given order. The first curve is traversed
//!   towards its joint with the second and every following curve head-to-tail from there; a
//!   single curve follows its own direction, except that a closed circle or ellipse always
//!   runs counter-clockwise about the sketch normal.
//! - a positive distance moves to the right of that flow, a negative one to the left: a
//!   counter-clockwise arc or circle grows, and a curve traversed backwards moves to the left
//!   of its own direction.
//! - three curve ends meeting at one point make a branch, and a closed curve cannot share a
//!   chain with other curves: neither is a simple chain.
//!
//! Each curve is offset along its own geometry: a line gives a line, an arc a concentric arc,
//! a circle a concentric circle. Every other kind (ellipses, elliptical arcs, conics,
//! splines) gives a control-point spline within 1e-6 of the exact offset curve, with the
//! loops where that curve crosses back over itself cut away. Consecutive children are joined
//! where they meet: children that separate at a joint are extended along their own geometry
//! (a spline along its end pieces) and children that overlap are cut back, so neighbouring
//! children share their joint point and a closed chain gives a closed child chain.
//!
//! A child that shrinks to nothing (an arc or circle whose radius would not stay positive, a
//! piece cut back past its other end, a closed curve whose offset turns inside out) vanishes.
//! With `isTopologyMatched` (the default) that fails the call; otherwise the curve has no
//! child, and the call fails only when nothing is left.

use std::f64::consts::TAU;

use cw_expr::ParameterTable;
use cw_geom::{Arc3D, Circle3D, NurbsCurve3};
use cw_math::{Point3, Vector3};
use cw_units::UnitContext;

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::patterns::ValueInput;
use crate::sketch::Sketch;
use crate::solve::features;
use crate::spline_fit::approximate;
use crate::trim::Shape;

/// The distance within which curve ends meet, a point lies on a curve, and a spline child
/// follows the exact offset curve (cm).
const OFFSET_TOL: f64 = 1e-6;

/// The retired `Sketch.offset` uses its offset only when `|offset|` exceeds this; otherwise
/// the distance comes from the direction point.
const RETIRED_OFFSET_EPSILON: f64 = 1e-6;

/// Newton iterations allowed to find a joint or a crossing.
const NEWTON_STEPS: usize = 60;

/// Samples per parameter interval in the search for loops of a spline child.
const LOOP_SAMPLES: usize = 512;

/// The offset input, created by `GeometricConstraints.createOffsetInput(curves, offset)`.
#[derive(Clone, Debug)]
pub struct OffsetConstraintInput {
    /// The end-connected chain of curves to offset, in chain order. Each entry names a curve
    /// by id; applying the input uses that curve's current geometry.
    curves: Vec<SketchCurve>,
    /// The distance as given: a real in cm or a length expression. Positive = right of the
    /// chain's flow.
    offset: ValueInput,
    /// The evaluated distance in cm, never zero.
    distance: f64,
    /// A point on one of the input curves where the offset dimension is attached; `None` lets
    /// the creator choose.
    dimension_point: Option<Point3>,
    /// When true, every input curve must keep its own child; an offset in which some curve
    /// vanishes fails. When false such curves drop out.
    is_topology_matched: bool,
    /// The parameters the offset expression is evaluated against.
    parameters: ParameterTable,
}

/// The parameters of an input created outside a sketch: none, in centimetres.
fn empty_parameters() -> ParameterTable {
    ParameterTable::new(UnitContext::default())
}

/// The distance an offset value gives: a length in cm that is finite and not exactly zero.
fn evaluate_offset(offset: &ValueInput, parameters: &ParameterTable) -> Result<f64, SketchError> {
    let d = offset.evaluate(parameters, true)?;
    if !d.is_finite() {
        return Err(SketchError::InvalidArgument("value"));
    }
    if d == 0.0 {
        return Err(SketchError::InvalidArgument("offset distance"));
    }
    Ok(d)
}

impl OffsetConstraintInput {
    /// `createOffsetInput(curves, offset)` outside any sketch: the offset expression sees no
    /// parameters. Fails with code 3 for an empty curves array
    /// (`InvalidArgument("curves")`), an expression that does not evaluate as a length
    /// ([`SketchError::InvalidExpression`]) or a distance of exactly zero
    /// (`InvalidArgument("offset distance")`). The dimension point starts unset and
    /// `isTopologyMatched` true.
    pub fn new(curves: Vec<SketchCurve>, offset: ValueInput) -> Result<Self, SketchError> {
        Self::with_parameters(curves, offset, empty_parameters())
    }

    fn with_parameters(
        curves: Vec<SketchCurve>,
        offset: ValueInput,
        parameters: ParameterTable,
    ) -> Result<Self, SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        let distance = evaluate_offset(&offset, &parameters)?;
        Ok(Self {
            curves,
            offset,
            distance,
            dimension_point: None,
            is_topology_matched: true,
            parameters,
        })
    }

    /// `curves` setter: an empty array fails with code 3 (`InvalidArgument("curves")`) and
    /// keeps the old curves.
    pub fn set_curves(&mut self, curves: Vec<SketchCurve>) -> Result<(), SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        self.curves = curves;
        Ok(())
    }

    /// `curves` getter.
    #[must_use]
    pub fn curves(&self) -> &[SketchCurve] {
        &self.curves
    }

    /// `offset` setter: the value is evaluated at once. An expression that does not evaluate
    /// as a length fails with [`SketchError::InvalidExpression`], a distance of exactly zero
    /// with `InvalidArgument("offset distance")` (both code 3); the old value is kept.
    pub fn set_offset(&mut self, offset: ValueInput) -> Result<(), SketchError> {
        self.distance = evaluate_offset(&offset, &self.parameters)?;
        self.offset = offset;
        Ok(())
    }

    /// `offset` getter: the value as given.
    #[must_use]
    pub fn offset(&self) -> &ValueInput {
        &self.offset
    }

    /// The evaluated offset distance in cm.
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// `dimensionPoint` setter. The point is checked when the input is applied.
    pub fn set_dimension_point(&mut self, point: Option<Point3>) {
        self.dimension_point = point;
    }

    /// `dimensionPoint` getter.
    #[must_use]
    pub fn dimension_point(&self) -> Option<Point3> {
        self.dimension_point
    }

    /// `isTopologyMatched` setter.
    pub fn set_is_topology_matched(&mut self, matched: bool) {
        self.is_topology_matched = matched;
    }

    /// `isTopologyMatched` getter.
    #[must_use]
    pub fn is_topology_matched(&self) -> bool {
        self.is_topology_matched
    }
}

/// The offset constraint created by `addOffset2`/`addTwoSidesOffset` and the retired
/// creators. `dimension` is the SketchOffsetCurvesDimension the creator made, or `None` on
/// the retired paths and after the dimension was deleted. Parents and children are stored
/// as ids in chain order.
#[derive(Clone, Debug)]
pub struct OffsetConstraint {
    /// The originals' ids, live references into the owning sketch, in chain order. Deleting
    /// a parent removes its id here.
    parent_curve_ids: Vec<EntityId>,
    /// The created children's ids, in chain order; a curve that dropped out has no entry,
    /// and deleting a child removes its id.
    child_curve_ids: Vec<EntityId>,
    /// The offset in cm.
    distance: f64,
    /// Mirrors the input's flag.
    is_topology_matched: bool,
    /// True for the second side of a two-sided offset created with `linkOffsets`: its
    /// distance is the negation of the first side's.
    is_linked: bool,
    /// The automatically created offset dimension's id.
    pub(crate) dimension: Option<crate::dimensions::DimensionId>,
    /// The input curve the dimension is anchored on: the first input curve through the
    /// dimension point, or the first input curve when the point was left unset. `None` on
    /// the retired paths, which record no dimension.
    reference_curve: Option<EntityId>,
}

impl OffsetConstraint {
    /// `parentCurves` getter: the originals' ids; resolve each through
    /// [`Sketch::entity_by_id`].
    #[must_use]
    pub fn parent_curve_ids(&self) -> &[EntityId] {
        &self.parent_curve_ids
    }

    /// Drop a deleted entity from the parent and child lists. Returns true when the
    /// constraint must be retired together with its dimension: its reference curve was
    /// deleted, or it no longer relates anything (no parent or no child left).
    pub(crate) fn forget(&mut self, id: EntityId) -> bool {
        self.parent_curve_ids.retain(|p| *p != id);
        self.child_curve_ids.retain(|c| *c != id);
        self.reference_curve == Some(id)
            || self.parent_curve_ids.is_empty()
            || self.child_curve_ids.is_empty()
    }

    /// A copy of this relation with `from` replaced by `to` among its parents and children,
    /// carrying no dimension: the relation a split line's new piece takes over.
    pub(crate) fn copied_onto(&self, from: EntityId, to: EntityId) -> Self {
        let swap = |ids: &[EntityId]| {
            ids.iter()
                .map(|i| if *i == from { to } else { *i })
                .collect()
        };
        Self {
            parent_curve_ids: swap(&self.parent_curve_ids),
            child_curve_ids: swap(&self.child_curve_ids),
            distance: self.distance,
            is_topology_matched: self.is_topology_matched,
            is_linked: self.is_linked,
            dimension: None,
            reference_curve: None,
        }
    }

    /// True when `id` is one of the relation's parents or children.
    pub(crate) fn relates(&self, id: EntityId) -> bool {
        self.parent_curve_ids.contains(&id) || self.child_curve_ids.contains(&id)
    }

    /// `childCurves` getter: the created children's ids.
    #[must_use]
    pub fn child_curve_ids(&self) -> &[EntityId] {
        &self.child_curve_ids
    }

    /// `distance` getter (read-only, cm).
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// `isTopologyMatched` getter.
    #[must_use]
    pub fn is_topology_matched(&self) -> bool {
        self.is_topology_matched
    }

    /// True for the second side of a two-sided offset created with `linkOffsets`, whose
    /// distance follows the first side's, negated.
    #[must_use]
    pub fn is_linked(&self) -> bool {
        self.is_linked
    }

    /// `dimension` getter: the automatically created offset dimension's id, or `None` on the
    /// retired paths or after the dimension was deleted.
    #[must_use]
    pub fn dimension(&self) -> Option<crate::dimensions::DimensionId> {
        self.dimension
    }
}

/// One input curve in the chain: its parametric form and whether the flow runs along its
/// parameter.
struct Link {
    shape: Shape,
    lo: f64,
    hi: f64,
    forward: bool,
}

impl Link {
    /// The parameter where the flow enters the curve.
    fn enter(&self) -> f64 {
        if self.forward { self.lo } else { self.hi }
    }

    /// The flow direction at `t`.
    fn flow(&self, t: f64) -> Vector3 {
        let d = self.shape.eval(t).1;
        if self.forward { d } else { -d }
    }
}

/// The input curves as an oriented chain.
struct Chain {
    links: Vec<Link>,
    /// True when the last curve leads back into the first.
    closed: bool,
}

fn near(a: Point3, b: Point3) -> bool {
    a.distance_to(b) <= OFFSET_TOL
}

/// True when a closed circle or ellipse runs counter-clockwise about the sketch normal along
/// its parameter.
fn counter_clockwise(normal: Vector3) -> bool {
    normal.z >= 0.0
}

/// Orient `curves` as a chain: the first curve towards its joint with the second, every
/// following curve head-to-tail. Fails with code 3 when the curves are not a simple chain
/// (a branch, or a closed curve among others) or do not connect in the given order.
fn build_chain(curves: &[SketchCurve]) -> Result<Chain, SketchError> {
    let not_simple = SketchError::OffsetInput("not_simple_chain");
    let could_not = SketchError::OffsetInput("could_not_offset");
    let shapes: Vec<Shape> = curves
        .iter()
        .map(|c| Shape::of(&c.curve).ok_or(could_not.clone()))
        .collect::<Result<_, _>>()?;
    if shapes.len() == 1 {
        let shape = shapes.into_iter().next().expect("one curve");
        let (lo, hi) = shape.domain();
        if let Shape::Line(l) = &shape
            && l.direction().length() <= OFFSET_TOL
        {
            return Err(could_not);
        }
        let forward = match &shape {
            Shape::Circle(c) => counter_clockwise(c.normal()),
            Shape::Ellipse(e) => counter_clockwise(e.normal()),
            _ => true,
        };
        return Ok(Chain {
            links: vec![Link {
                shape,
                lo,
                hi,
                forward,
            }],
            closed: false,
        });
    }
    if shapes.iter().any(Shape::closed) {
        return Err(not_simple);
    }
    let ends: Vec<(Point3, Point3)> = shapes
        .iter()
        .map(|s| {
            let (lo, hi) = s.domain();
            (s.point(lo), s.point(hi))
        })
        .collect();
    if ends.iter().any(|(a, b)| a.distance_to(*b) <= OFFSET_TOL) {
        return Err(could_not);
    }
    // A branch: three or more curve ends at one point.
    let all: Vec<Point3> = ends.iter().flat_map(|(a, b)| [*a, *b]).collect();
    if all
        .iter()
        .any(|p| all.iter().filter(|q| near(*p, **q)).count() >= 3)
    {
        return Err(not_simple);
    }
    let (s1, e1) = ends[1];
    let first_forward = if near(ends[0].1, s1) || near(ends[0].1, e1) {
        true
    } else if near(ends[0].0, s1) || near(ends[0].0, e1) {
        false
    } else {
        return Err(could_not);
    };
    let mut links = Vec::with_capacity(shapes.len());
    let mut current = if first_forward { ends[0].1 } else { ends[0].0 };
    for (i, shape) in shapes.into_iter().enumerate() {
        let forward = if i == 0 {
            first_forward
        } else if near(ends[i].0, current) {
            true
        } else if near(ends[i].1, current) {
            false
        } else {
            return Err(could_not);
        };
        if i > 0 {
            current = if forward { ends[i].1 } else { ends[i].0 };
        }
        let (lo, hi) = shape.domain();
        links.push(Link {
            shape,
            lo,
            hi,
            forward,
        });
    }
    let start = links[0].shape.point(links[0].enter());
    Ok(Chain {
        closed: near(current, start),
        links,
    })
}

/// The curve a child lies on, in its parent's parameter.
#[derive(Clone)]
enum Carrier {
    /// The parent line moved by `shift`.
    Line {
        start: Point3,
        dir: Vector3,
        shift: Vector3,
    },
    /// A circle concentric with an arc or circle parent; the parameter is the angle past
    /// `base` from `u` towards `v`.
    Circle {
        center: Point3,
        normal: Vector3,
        u: Vector3,
        v: Vector3,
        radius: f64,
        base: f64,
    },
    /// The exact offset of any other curve: the parent point moved by `offset` along the
    /// right-hand normal of the parameter direction.
    Exact {
        shape: Shape,
        offset: f64,
        /// The parameter period of a closed parent.
        period: Option<(f64, f64)>,
    },
}

impl Carrier {
    /// The point and the first derivative at `t`.
    fn eval(&self, t: f64) -> (Point3, Vector3) {
        match self {
            Self::Line { start, dir, shift } => (*start + *dir * t + *shift, *dir),
            Self::Circle {
                center,
                u,
                v,
                radius,
                base,
                ..
            } => {
                let (s, c) = (base + t).sin_cos();
                (
                    *center + *u * (radius * c) + *v * (radius * s),
                    *u * (-radius * s) + *v * (radius * c),
                )
            }
            Self::Exact { .. } => {
                let h = 1e-7;
                let p = self.point(t);
                let d = (self.point(t + h) - self.point(t - h)) * (0.5 / h);
                (p, d)
            }
        }
    }

    fn point(&self, t: f64) -> Point3 {
        match self {
            Self::Exact {
                shape,
                offset,
                period,
            } => {
                let t = match period {
                    Some((lo, hi)) => lo + (t - lo).rem_euclid(hi - lo),
                    None => t,
                };
                let (p, d) = shape.eval_extended(t);
                let right = d.cross(Vector3::Z);
                let len = right.length();
                if len == 0.0 {
                    p
                } else {
                    p + right * (offset / len)
                }
            }
            _ => self.eval(t).0,
        }
    }
}

/// The carrier of the child of `link` at signed distance `d` (positive = right of the
/// flow), or `None` when the child vanishes (a radius that would not stay positive).
fn carrier(link: &Link, d: f64) -> Result<Option<Carrier>, SketchError> {
    let side = if link.forward { d } else { -d };
    Ok(Some(match &link.shape {
        Shape::Line(l) => {
            let dir = l.direction();
            let right = dir.cross(Vector3::Z);
            if right.length() <= f64::EPSILON * dir.length().max(1.0) {
                return Err(SketchError::InternalValidation(
                    "offset_direction_undefined",
                ));
            }
            Carrier::Line {
                start: l.start(),
                dir,
                shift: right.normalized() * side,
            }
        }
        Shape::Arc(a) => {
            // The arc runs counter-clockwise about its normal; right of its parameter
            // direction is outward when that normal is the sketch normal.
            let outward = if counter_clockwise(a.normal()) {
                side
            } else {
                -side
            };
            let radius = a.radius() + outward;
            if radius <= 0.0 {
                return Ok(None);
            }
            Carrier::Circle {
                center: a.center(),
                normal: a.normal(),
                u: a.reference_vector(),
                v: a.normal().cross(a.reference_vector()),
                radius,
                base: a.start_angle(),
            }
        }
        Shape::Circle(c) => {
            // A closed circle flows counter-clockwise: positive is outward.
            let radius = c.radius() + d;
            if radius <= 0.0 {
                return Ok(None);
            }
            Carrier::Circle {
                center: c.center(),
                normal: c.normal(),
                u: c.reference_vector(),
                v: c.normal().cross(c.reference_vector()),
                radius,
                base: 0.0,
            }
        }
        shape => Carrier::Exact {
            shape: shape.clone(),
            offset: side,
            period: shape.closed().then_some((link.lo, link.hi)),
        },
    }))
}

/// A child being planned: its carrier and its parameter interval `[a, b]`.
#[derive(Clone)]
struct Child {
    carrier: Carrier,
    a: f64,
    b: f64,
    forward: bool,
}

impl Child {
    fn leave(&self) -> f64 {
        if self.forward { self.b } else { self.a }
    }

    fn enter(&self) -> f64 {
        if self.forward { self.a } else { self.b }
    }

    fn set_leave(&mut self, t: f64) {
        if self.forward { self.b = t } else { self.a = t }
    }

    fn set_enter(&mut self, t: f64) {
        if self.forward { self.a = t } else { self.b = t }
    }

    /// True when the child still has extent after its ends were moved.
    fn has_extent(&self) -> bool {
        let span = self.b - self.a;
        match &self.carrier {
            Carrier::Line { dir, .. } => span * dir.length() > OFFSET_TOL,
            Carrier::Circle { radius, .. } => span * radius > OFFSET_TOL && span <= TAU,
            Carrier::Exact { .. } => span > 0.0,
        }
    }
}

/// The parameters where `first` (near `s`) meets `second` (near `t`), found with Newton
/// steps in the sketch plane from the seed. `None` when the two do not meet there.
fn meet(first: &Carrier, mut s: f64, second: &Carrier, mut t: f64) -> Option<(f64, f64)> {
    for _ in 0..NEWTON_STEPS {
        let (p, dp) = first.eval(s);
        let (q, dq) = second.eval(t);
        let (fx, fy) = (p.x - q.x, p.y - q.y);
        if fx.hypot(fy) <= 1e-12 * (1.0 + p.x.abs().max(p.y.abs())) {
            return Some((s, t));
        }
        let det = dp.y * dq.x - dp.x * dq.y;
        if !det.is_finite() || det.abs() <= 1e-14 * dp.length() * dq.length() {
            return None;
        }
        s += (fx * dq.y - fy * dq.x) / det;
        t += (dp.y * fx - dp.x * fy) / det;
        if !s.is_finite() || !t.is_finite() {
            return None;
        }
    }
    let (p, q) = (first.point(s), second.point(t));
    (p.distance_to(q) <= OFFSET_TOL * 1e-3).then_some((s, t))
}

/// Join the surviving children where they meet: each consecutive pair (and, for a closed
/// chain, the last and the first) gets its shared joint. Returns the joints as
/// `(position, child before, child after)`.
fn join(
    children: &mut [Option<Child>],
    closed: bool,
) -> Result<Vec<(Point3, usize, usize)>, SketchError> {
    let alive: Vec<usize> = (0..children.len())
        .filter(|i| children[*i].is_some())
        .collect();
    let mut pairs: Vec<(usize, usize)> = alive.windows(2).map(|w| (w[0], w[1])).collect();
    if closed && alive.len() >= 2 {
        pairs.push((alive[alive.len() - 1], alive[0]));
    }
    let mut joints = Vec::with_capacity(pairs.len());
    for (i, j) in pairs {
        let (first, second) = (
            children[i].clone().expect("alive"),
            children[j].clone().expect("alive"),
        );
        let (s, t) = meet(
            &first.carrier,
            first.leave(),
            &second.carrier,
            second.enter(),
        )
        .ok_or(SketchError::OffsetInput("creation_failed"))?;
        let p = first.carrier.point(s);
        children[i].as_mut().expect("alive").set_leave(s);
        children[j].as_mut().expect("alive").set_enter(t);
        joints.push((p, i, j));
    }
    Ok(joints)
}

/// Where segment `p0 p1` crosses segment `q0 q1` in the sketch plane, as the fractions along
/// each, strictly inside both.
fn segments_cross(p0: Point3, p1: Point3, q0: Point3, q1: Point3) -> Option<(f64, f64)> {
    let (rx, ry) = (p1.x - p0.x, p1.y - p0.y);
    let (sx, sy) = (q1.x - q0.x, q1.y - q0.y);
    let den = rx * sy - ry * sx;
    if den == 0.0 {
        return None;
    }
    let (qx, qy) = (q0.x - p0.x, q0.y - p0.y);
    let a = (qx * sy - qy * sx) / den;
    let b = (qx * ry - qy * rx) / den;
    ((0.0..1.0).contains(&a) && (0.0..1.0).contains(&b) && a > 0.0 && b > 0.0).then_some((a, b))
}

/// Twice the signed area enclosed by the closed polygon through `points`.
fn signed_area(points: &[Point3]) -> f64 {
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(p, q)| p.x * q.y - q.x * p.y)
        .sum()
}

/// Samples of `carrier` along the parameter intervals, as `(parameter, point)`.
fn sample(carrier: &Carrier, intervals: &[(f64, f64)]) -> Vec<(f64, Point3)> {
    let mut out = Vec::new();
    for (k, &(a, b)) in intervals.iter().enumerate() {
        for i in 0..=LOOP_SAMPLES {
            if k > 0 && i == 0 {
                continue;
            }
            let t = a + (b - a) * (i as f64 / LOOP_SAMPLES as f64);
            out.push((t, carrier.point(t)));
        }
    }
    out
}

/// `intervals` without the open parameter range `(s, t)`.
fn cut_out(intervals: &[(f64, f64)], s: f64, t: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(a, b) in intervals {
        if b <= s || a >= t {
            out.push((a, b));
            continue;
        }
        if a < s {
            out.push((a, s));
        }
        if b > t {
            out.push((t, b));
        }
    }
    out
}

/// The parameter intervals of the spline child on `[a, b]` once the loops where its curve
/// crosses back over itself are cut away, or `None` when the child vanishes. On a closed
/// child the loop turning against `orientation` (the sign of the parent's enclosed area) is
/// the one removed, and the child vanishes when what is left turns against it too.
fn untangle(
    carrier: &Carrier,
    a: f64,
    b: f64,
    orientation: Option<f64>,
) -> Option<Vec<(f64, f64)>> {
    let mut intervals = vec![(a, b)];
    for _ in 0..64 {
        let samples = sample(carrier, &intervals);
        let n = samples.len();
        let mut found = None;
        'search: for i in 0..n.saturating_sub(1) {
            for j in i + 2..n.saturating_sub(1) {
                if orientation.is_some() && i == 0 && j == n - 2 {
                    continue;
                }
                if let Some((x, y)) = segments_cross(
                    samples[i].1,
                    samples[i + 1].1,
                    samples[j].1,
                    samples[j + 1].1,
                ) {
                    let s0 = samples[i].0 + (samples[i + 1].0 - samples[i].0) * x;
                    let t0 = samples[j].0 + (samples[j + 1].0 - samples[j].0) * y;
                    let (s, t) = meet(carrier, s0, carrier, t0).unwrap_or((s0, t0));
                    found = Some((s.min(t), s.max(t), i, j));
                    break 'search;
                }
            }
        }
        let Some((s, t, i, j)) = found else { break };
        match orientation {
            None => intervals = cut_out(&intervals, s, t),
            Some(sign) => {
                let inner: Vec<Point3> = samples[i + 1..=j].iter().map(|(_, p)| *p).collect();
                if signed_area(&inner) * sign < 0.0 {
                    intervals = cut_out(&intervals, s, t);
                } else {
                    // Keep the loop between the crossing parameters; drop the rest.
                    let mut kept = Vec::new();
                    for &(x, y) in &intervals {
                        let (lo, hi) = (x.max(s), y.min(t));
                        if lo < hi {
                            kept.push((lo, hi));
                        }
                    }
                    intervals = kept;
                }
            }
        }
        if intervals.is_empty() {
            return None;
        }
    }
    let samples = sample(carrier, &intervals);
    let points: Vec<Point3> = samples.iter().map(|(_, p)| *p).collect();
    match orientation {
        Some(sign) => {
            let area = signed_area(&points);
            (area * sign > 0.0).then_some(intervals)
        }
        None => {
            let length: f64 = points.windows(2).map(|w| w[0].distance_to(w[1])).sum();
            (length > OFFSET_TOL).then_some(intervals)
        }
    }
}

/// The control-point spline of a spline child: each interval approximated within the
/// offset tolerance, the pieces merged at their corners. `None` when no approximation is
/// found or the child vanishes.
fn spline_child(carrier: &Carrier, a: f64, b: f64, link: &Link) -> Option<CurveGeometry> {
    let orientation = link.shape.closed().then(|| {
        let points: Vec<Point3> = (0..LOOP_SAMPLES)
            .map(|i| {
                link.shape
                    .point(link.lo + (link.hi - link.lo) * (i as f64 / LOOP_SAMPLES as f64))
            })
            .collect();
        signed_area(&points).signum()
    });
    let intervals = untangle(carrier, a, b, orientation)?;
    let mut curve: Option<NurbsCurve3> = None;
    for (x, y) in intervals {
        let piece = approximate(|t| carrier.point(t), x, y, OFFSET_TOL)?;
        curve = Some(match curve {
            None => piece,
            Some(c) => c.merge(&piece).ok()?,
        });
    }
    let c = curve?;
    Some(CurveGeometry::ControlPointSpline {
        degree: u32::try_from(c.degree()).ok()?,
        control_points: c.control_points().to_vec(),
        knots: c.knots().to_vec(),
    })
}

/// The finished geometry of a planned child, or `None` when it vanished.
fn child_geometry(
    child: &Child,
    link: &Link,
) -> Result<Option<(CurveKind, CurveGeometry)>, SketchError> {
    let failed = || SketchError::OffsetInput("creation_failed");
    Ok(match &child.carrier {
        Carrier::Line { .. } => Some((
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(
                child.carrier.point(child.a),
                child.carrier.point(child.b),
            )),
        )),
        Carrier::Circle {
            center,
            normal,
            u,
            radius,
            base,
            ..
        } => match link.shape {
            Shape::Circle(_) => Some((
                CurveKind::Circle,
                CurveGeometry::Circle(
                    Circle3D::create_by_center(*center, *normal, *radius).map_err(|_| failed())?,
                ),
            )),
            _ => Some((
                CurveKind::Arc,
                CurveGeometry::Arc(
                    Arc3D::create_by_center(
                        *center,
                        *normal,
                        *u,
                        *radius,
                        (base + child.a).rem_euclid(TAU),
                        (base + child.b).rem_euclid(TAU),
                    )
                    .map_err(|_| failed())?,
                ),
            )),
        },
        Carrier::Exact { .. } => spline_child(&child.carrier, child.a, child.b, link)
            .map(|g| (CurveKind::ControlPointSpline, g)),
    })
}

/// One side's planned offset: a geometry per input curve (`None` where the curve dropped
/// out) and the joints the children share, as `(position, child before, child after)`.
struct Plan {
    children: Vec<Option<(CurveKind, CurveGeometry)>>,
    joints: Vec<(Point3, usize, usize)>,
}

/// Plan the offset of `chain` at signed distance `d`. A child that vanishes fails the call
/// with code 3 when `matched`; otherwise it drops out and the neighbours are joined again.
/// Nothing left fails too.
fn plan(chain: &Chain, d: f64, matched: bool) -> Result<Plan, SketchError> {
    let vanished = || SketchError::OffsetInput("creation_failed");
    let mut alive: Vec<bool> = vec![true; chain.links.len()];
    loop {
        let mut children: Vec<Option<Child>> = Vec::with_capacity(chain.links.len());
        for (link, keep) in chain.links.iter().zip(&alive) {
            let child = if *keep {
                carrier(link, d)?.map(|carrier| Child {
                    carrier,
                    a: link.lo,
                    b: link.hi,
                    forward: link.forward,
                })
            } else {
                None
            };
            children.push(child);
        }
        if let Some(i) = (0..children.len()).find(|i| alive[*i] && children[*i].is_none()) {
            if matched {
                return Err(vanished());
            }
            alive[i] = false;
            continue;
        }
        let joints = join(&mut children, chain.closed)?;
        if let Some(i) =
            (0..children.len()).find(|i| children[*i].as_ref().is_some_and(|c| !c.has_extent()))
        {
            if matched {
                return Err(vanished());
            }
            alive[i] = false;
            continue;
        }
        let mut geometries = Vec::with_capacity(children.len());
        let mut dropped = None;
        for (i, (child, link)) in children.iter().zip(&chain.links).enumerate() {
            match child {
                None => geometries.push(None),
                Some(child) => match child_geometry(child, link)? {
                    Some(g) => geometries.push(Some(g)),
                    None => {
                        dropped = Some(i);
                        break;
                    }
                },
            }
        }
        if let Some(i) = dropped {
            if matched {
                return Err(vanished());
            }
            alive[i] = false;
            continue;
        }
        if geometries.iter().all(Option::is_none) {
            return Err(SketchError::OffsetInput("no_geometry"));
        }
        return Ok(Plan {
            children: geometries,
            joints,
        });
    }
}

/// The dimension anchor of an input without a dimension point: the point at the middle of
/// the first curve's parameter range.
fn default_anchor(chain: &Chain) -> Point3 {
    let first = &chain.links[0];
    first.shape.point(0.5 * (first.lo + first.hi))
}

/// True when `p` lies on one of `chain`'s curves within the offset tolerance.
fn on_chain(chain: &Chain, p: Point3) -> bool {
    chain
        .links
        .iter()
        .any(|l| l.shape.point(l.shape.nearest_param(p)).distance_to(p) <= OFFSET_TOL)
}

impl Sketch {
    /// `createOffsetInput(curves, offset)` on this sketch: the offset expression is
    /// evaluated against the sketch's parameters. Fails with code 3 for an empty curves
    /// array (`InvalidArgument("curves")`), an entry that names something other than a curve
    /// of this sketch (`OffsetInput("invalid_curve")`), a curve this sketch does not hold
    /// (`OffsetInput("curve_not_in_sketch")`), and the distance failures of
    /// [`OffsetConstraintInput::set_offset`].
    pub fn create_offset_input(
        &self,
        curves: Vec<SketchCurve>,
        offset: ValueInput,
    ) -> Result<OffsetConstraintInput, SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        self.live_offset_curves(&curves)?;
        OffsetConstraintInput::with_parameters(curves, offset, self.parameters.clone())
    }

    /// Resolve the input curves against this sketch: each entry names a curve by id and the
    /// offset uses that curve's current geometry. An id this sketch does not hold fails
    /// with `OffsetInput("curve_not_in_sketch")`, an id naming something other than a curve
    /// with `OffsetInput("invalid_curve")` (code 3).
    fn live_offset_curves(&self, curves: &[SketchCurve]) -> Result<Vec<SketchCurve>, SketchError> {
        curves
            .iter()
            .map(|c| match self.entity_by_id(c.id()) {
                Some(SketchEntity::Curve(live)) => Ok(live.clone()),
                Some(_) => Err(SketchError::OffsetInput("invalid_curve")),
                None => Err(SketchError::OffsetInput("curve_not_in_sketch")),
            })
            .collect()
    }

    /// The checks of an input being applied, in order: the curves (each must still be a
    /// curve of this sketch), the chain (a simple chain connected in the given order), then
    /// the dimension point (within 1e-6 of an input curve, else
    /// `OffsetInput("dimension_point_not_on_curve")`).
    fn validate_offset_input(
        &self,
        input: &OffsetConstraintInput,
    ) -> Result<(Vec<SketchCurve>, Chain), SketchError> {
        if input.curves().is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        let curves = self.live_offset_curves(input.curves())?;
        let chain = build_chain(&curves)?;
        if let Some(point) = input.dimension_point()
            && !on_chain(&chain, point)
        {
            return Err(SketchError::OffsetInput("dimension_point_not_on_curve"));
        }
        Ok((curves, chain))
    }

    /// Create the planned children and record the constraint. The joints become one new
    /// point each, shared by the two children meeting there; every other defining point of a
    /// child is a new point. Children get fresh flags. `dimension_text_position` is `Some`
    /// on the input paths, which create the linked SketchOffsetCurvesDimension; the retired
    /// paths pass `None` and record no dimension. The dimension holds the index the
    /// constraint will occupy; retiring an offset removes its dimension and renumbers the
    /// later ones, so the index stays valid.
    fn commit_offset(
        &mut self,
        curves: &[SketchCurve],
        plan: Plan,
        distance: f64,
        is_topology_matched: bool,
        is_linked: bool,
        dimension_text_position: Option<Point3>,
    ) -> OffsetConstraint {
        let joints: Vec<(Point3, usize, usize, EntityId)> = plan
            .joints
            .iter()
            .map(|&(p, i, j)| (p, i, j, self.add_raw_point(p)))
            .collect();
        let mut child_curve_ids = Vec::new();
        for (index, planned) in plan.children.into_iter().enumerate() {
            let Some((kind, geometry)) = planned else {
                continue;
            };
            let refs = features(&geometry)
                .into_iter()
                .map(|f| {
                    joints
                        .iter()
                        .find(|(p, i, j, _)| (*i == index || *j == index) && near(*p, f))
                        .map_or_else(|| self.add_raw_point(f), |joint| joint.3)
                })
                .collect();
            child_curve_ids.push(self.push_curve(kind, geometry, refs));
        }
        let mut dimension = None;
        let reference_curve = dimension_text_position.map(|p| {
            curves
                .iter()
                .find(|c| {
                    Shape::of(&c.curve)
                        .is_some_and(|s| s.point(s.nearest_param(p)).distance_to(p) <= OFFSET_TOL)
                })
                .unwrap_or(&curves[0])
                .id()
        });
        if let Some(text_position) = dimension_text_position {
            let dim = self
                .commit_dimension(
                    crate::dimensions::DimensionKind::OffsetCurves {
                        offset_constraint: self.offsets.len(),
                    },
                    distance,
                    text_position,
                    true,
                )
                .expect("each offset dimension has a unique signature");
            dimension = Some(dim.id());
        }
        let constraint = OffsetConstraint {
            parent_curve_ids: curves.iter().map(SketchCurve::id).collect(),
            child_curve_ids,
            distance,
            is_topology_matched,
            is_linked,
            dimension,
            reference_curve,
        };
        self.offsets.push(constraint.clone());
        constraint
    }

    /// `addOffset2(input) → OffsetConstraint`: creates the child curves, the offset
    /// constraint and its driving SketchOffsetCurvesDimension, valued at the signed distance,
    /// whose text position is the input's dimension point, or when unset the point at the
    /// middle of the first input curve's parameter range. Fails with code 3 on the input checks
    /// (see [`Sketch::create_offset_input`]), a chain that is not simple
    /// (`OffsetInput("not_simple_chain")`) or does not connect in order
    /// (`OffsetInput("could_not_offset")`), a dimension point off the curves, a vanishing
    /// child under topology matching (`OffsetInput("creation_failed")`) and an empty result
    /// (`OffsetInput("no_geometry")`). Nothing changes on failure.
    pub fn add_offset2(
        &mut self,
        input: &OffsetConstraintInput,
    ) -> Result<OffsetConstraint, SketchError> {
        let (curves, chain) = self.validate_offset_input(input)?;
        let plan = plan(&chain, input.distance(), input.is_topology_matched())?;
        Ok(self.commit_offset(
            &curves,
            plan,
            input.distance(),
            input.is_topology_matched(),
            false,
            Some(
                input
                    .dimension_point()
                    .unwrap_or_else(|| default_anchor(&chain)),
            ),
        ))
    }

    /// `addTwoSidesOffset(input, linkOffsets) → [OffsetConstraint; 2]`: one constraint per
    /// side, the first at the input's distance, the second at its negation, each with its own
    /// dimension. With `linkOffsets` the second side is recorded as linked to the first
    /// ([`OffsetConstraint::is_linked`]). Both sides are planned before anything is created,
    /// so a failing side leaves the sketch untouched; the failures are
    /// [`Sketch::add_offset2`]'s.
    pub fn add_two_sides_offset(
        &mut self,
        input: &OffsetConstraintInput,
        link_offsets: bool,
    ) -> Result<Vec<OffsetConstraint>, SketchError> {
        let (curves, chain) = self.validate_offset_input(input)?;
        let distance = input.distance();
        let matched = input.is_topology_matched();
        let first = plan(&chain, distance, matched)?;
        let second = plan(&chain, -distance, matched)?;
        let text_position = Some(
            input
                .dimension_point()
                .unwrap_or_else(|| default_anchor(&chain)),
        );
        let first = self.commit_offset(&curves, first, distance, matched, false, text_position);
        let second = self.commit_offset(
            &curves,
            second,
            -distance,
            matched,
            link_offsets,
            text_position,
        );
        Ok(vec![first, second])
    }

    /// Retired: `GeometricConstraints.addOffset(curves, offset, basePoint) →
    /// OffsetConstraint`. Checks in order, all code 3: an empty curves array
    /// (`InvalidArgument("curves")`); each entry must be a curve of this sketch
    /// (`OffsetInput("invalid_curve")`, `OffsetInput("curve_not_in_sketch")`); `basePoint`
    /// within 1e-6 of an input curve (`InvalidGeometry("base_point_not_on_curve")`); then
    /// the offset is evaluated against the sketch's parameters
    /// ([`SketchError::InvalidExpression`]). The retired form never matches topology and
    /// records no dimension.
    pub fn add_offset(
        &mut self,
        curves: &[SketchCurve],
        offset: &ValueInput,
        base_point: Point3,
    ) -> Result<OffsetConstraint, SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InvalidArgument("curves"));
        }
        let curves = self.live_offset_curves(curves)?;
        let on_curve = curves.iter().any(|c| {
            Shape::of(&c.curve).is_some_and(|s| {
                s.point(s.nearest_param(base_point)).distance_to(base_point) <= OFFSET_TOL
            })
        });
        if !on_curve {
            return Err(SketchError::InvalidGeometry("base_point_not_on_curve"));
        }
        let distance = offset.evaluate(&self.parameters, true)?;
        if !distance.is_finite() {
            return Err(SketchError::InvalidArgument("offset"));
        }
        let chain = build_chain(&curves)?;
        let plan = plan(&chain, distance, false)?;
        Ok(self.commit_offset(&curves, plan, distance, false, false, None))
    }

    /// Retired: `Sketch.offset(curves, directionPoint, offset = 0)` → the new curves' ids.
    /// Offsets the chain to the side the direction point gives:
    /// 1. the base point is the point of the chain nearest `direction_point` (the earlier
    ///    curve wins a tie);
    /// 2. with `|offset| > 1e-6` the offset point is the base point moved `offset` towards
    ///    the direction point (a negative offset therefore goes the other way); otherwise it
    ///    is the direction point itself;
    /// 3. the distance is the length from the base point to the offset point, positive when
    ///    the offset point is right of the flow there (or on its tangent line), negative
    ///    otherwise.
    ///
    /// A direction point on the chain with no offset gives children on their parents. An
    /// empty chain and an entry that is not a curve of this sketch fail with code 2; the
    /// offset failures are [`Sketch::add_offset2`]'s, without topology matching. No
    /// dimension is recorded.
    pub fn offset(
        &mut self,
        curves: &[SketchCurve],
        direction_point: Point3,
        offset: Option<f64>,
    ) -> Result<Vec<EntityId>, SketchError> {
        if curves.is_empty() {
            return Err(SketchError::InternalValidation("empty_curve_chain"));
        }
        let curves: Vec<SketchCurve> = curves
            .iter()
            .map(|c| match self.entity_by_id(c.id()) {
                Some(SketchEntity::Curve(live)) => Ok(live.clone()),
                _ => Err(SketchError::InternalValidation("offset_entry")),
            })
            .collect::<Result<_, _>>()?;
        let chain = build_chain(&curves)?;
        let mut best: Option<(f64, &Link, f64)> = None;
        for link in &chain.links {
            let t = link.shape.nearest_param(direction_point);
            let dist = link.shape.point(t).distance_to(direction_point);
            if best.is_none_or(|(b, _, _)| dist < b) {
                best = Some((dist, link, t));
            }
        }
        let (_, link, t) = best.expect("a chain has a curve");
        let base = link.shape.point(t);
        let offset_point = match offset {
            Some(o) if o.is_finite() && o.abs() > RETIRED_OFFSET_EPSILON => {
                let towards = direction_point - base;
                let len = towards.length();
                if len > 0.0 {
                    base + towards * (o / len)
                } else {
                    base
                }
            }
            _ => direction_point,
        };
        let tangent = link.flow(t);
        let v = offset_point - base;
        let distance = if tangent.x * v.y - tangent.y * v.x <= 0.0 {
            v.length()
        } else {
            -v.length()
        };
        let plan = plan(&chain, distance, false)?;
        let constraint = self.commit_offset(&curves, plan, distance, false, false, None);
        Ok(constraint.child_curve_ids().to_vec())
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::entity::SketchEntity;
    use crate::error::SketchErrorCode;
    use crate::sketch::{Sketch, SketchCurveConstructionState};
    use cw_geom::{Ellipse3D, EllipticalArc3D};
    use cw_math::Matrix4;

    fn sketch() -> Sketch {
        Sketch::new("Offsets", Matrix4::IDENTITY)
    }

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn curve_of(s: &Sketch, id: EntityId) -> SketchCurve {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => c.clone(),
            _ => panic!("not a curve"),
        }
    }

    fn push_line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(a, b)),
            vec![],
        )
    }

    /// An arc about the sketch normal, counter-clockwise from `start` to `end` (radians).
    fn push_arc(s: &mut Sketch, c: Point3, r: f64, start: f64, end: f64) -> EntityId {
        let arc = Arc3D::create_by_center(c, Vector3::Z, Vector3::X, r, start, end).expect("arc");
        s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![])
    }

    fn input(s: &Sketch, ids: &[EntityId], d: f64) -> OffsetConstraintInput {
        s.create_offset_input(
            ids.iter().map(|id| curve_of(s, *id)).collect(),
            ValueInput::Real(d),
        )
        .expect("input")
    }

    /// The seed line AB, A = (1, 1), B = (5, 1).
    fn push_ab(s: &mut Sketch) -> EntityId {
        push_line(s, p(1.0, 1.0), p(5.0, 1.0))
    }

    fn line_of(s: &Sketch, id: EntityId) -> SketchLine {
        match curve_of(s, id).curve {
            CurveGeometry::Line(l) => l,
            other => panic!("not a line: {other:?}"),
        }
    }

    fn arc_of(s: &Sketch, id: EntityId) -> Arc3D {
        match curve_of(s, id).curve {
            CurveGeometry::Arc(a) => a,
            other => panic!("not an arc: {other:?}"),
        }
    }

    fn assert_near(a: Point3, b: Point3) {
        assert!(a.distance_to(b) < 1e-9, "{a:?} != {b:?}");
    }

    fn children(s: &Sketch, c: &OffsetConstraint) -> Vec<SketchCurve> {
        c.child_curve_ids()
            .iter()
            .map(|id| curve_of(s, *id))
            .collect()
    }

    /// The point of the spline child `curve` at each of `n + 1` evenly spaced parameters.
    fn spline_samples(curve: &SketchCurve, n: usize) -> Vec<Point3> {
        let shape = Shape::of(&curve.curve).expect("shape");
        assert_eq!(curve.kind, CurveKind::ControlPointSpline);
        let (lo, hi) = shape.domain();
        (0..=n)
            .map(|i| shape.point(lo + (hi - lo) * (i as f64 / n as f64)))
            .collect()
    }

    /// The distance from `q` to the curve `g`.
    fn distance_to(g: &CurveGeometry, q: Point3) -> f64 {
        let shape = Shape::of(g).expect("shape");
        shape.point(shape.nearest_param(q)).distance_to(q)
    }

    #[test]
    fn fresh_input_defaults() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let input = input(&s, &[ab], 0.3);
        assert_eq!(input.curves().len(), 1);
        assert_eq!(input.offset(), &ValueInput::Real(0.3));
        assert_eq!(input.distance(), 0.3);
        assert!(input.dimension_point().is_none());
        assert!(input.is_topology_matched());
    }

    #[test]
    fn the_input_checks_its_curves_and_evaluates_its_distance_at_once() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let curves = vec![curve_of(&s, ab)];
        let code3 = |e: &SketchError| assert_eq!(e.code(), SketchErrorCode::BadApiCallError);
        let err = OffsetConstraintInput::new(Vec::new(), ValueInput::Real(0.3)).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("curves"));
        code3(&err);
        // Exactly zero is refused; anything else is a distance.
        let err = OffsetConstraintInput::new(curves.clone(), ValueInput::Real(0.0)).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("offset distance"));
        assert_eq!(err.message(), "invalid argument offset distance");
        code3(&err);
        assert!(OffsetConstraintInput::new(curves.clone(), ValueInput::Real(1e-12)).is_ok());
        let err = OffsetConstraintInput::new(curves.clone(), ValueInput::Expression("nope".into()))
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidExpression);
        code3(&err);
        let err =
            OffsetConstraintInput::new(curves.clone(), ValueInput::Real(f64::NAN)).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("value"));
        // The setters keep the old value on failure.
        let mut input = OffsetConstraintInput::new(curves.clone(), ValueInput::Real(0.3)).unwrap();
        assert_eq!(
            input.set_offset(ValueInput::Real(0.0)).unwrap_err(),
            SketchError::InvalidArgument("offset distance")
        );
        assert_eq!(input.distance(), 0.3);
        assert_eq!(
            input.set_curves(Vec::new()).unwrap_err(),
            SketchError::InvalidArgument("curves")
        );
        assert_eq!(input.curves().len(), 1);
        input
            .set_offset(ValueInput::Expression("3 mm".into()))
            .unwrap();
        assert!((input.distance() - 0.3).abs() < 1e-12);
        // On a sketch the expression sees the sketch's parameters.
        let mut table = ParameterTable::new(UnitContext::default());
        table.add("d1", "2", "mm", "").expect("parameter");
        s.set_parameters(table);
        let input = s
            .create_offset_input(curves.clone(), ValueInput::Expression("d1".into()))
            .unwrap();
        assert!((input.distance() - 0.2).abs() < 1e-12);
        // A curve this sketch does not hold, and an id naming a point.
        let other = sketch();
        let err = other
            .create_offset_input(curves.clone(), ValueInput::Real(0.3))
            .unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("curve_not_in_sketch"));
        assert_eq!(err.message(), "curve not in this sketch");
        code3(&err);
        let point = s.add_raw_point(p(9.0, 9.0));
        let fake = SketchCurve::fresh(
            point,
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p(0.0, 0.0), p(1.0, 0.0))),
            vec![],
        );
        let err = s
            .create_offset_input(vec![fake], ValueInput::Real(0.3))
            .unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("invalid_curve"));
        code3(&err);
    }

    #[test]
    fn a_line_moves_right_of_its_flow() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let c = s.add_offset2(&input(&s, &[ab], 0.3)).unwrap();
        let l = line_of(&s, c.child_curve_ids()[0]);
        assert_near(l.start(), p(1.0, 0.7));
        assert_near(l.end(), p(5.0, 0.7));
        let c = s.add_offset2(&input(&s, &[ab], -0.3)).unwrap();
        assert_near(line_of(&s, c.child_curve_ids()[0]).start(), p(1.0, 1.3));
        // The reversed line BA flows −X: positive is +Y.
        let ba = push_line(&mut s, p(5.0, 1.0), p(1.0, 1.0));
        let c = s.add_offset2(&input(&s, &[ba], 0.3)).unwrap();
        assert_near(line_of(&s, c.child_curve_ids()[0]).start(), p(5.0, 1.3));
    }

    #[test]
    fn a_line_along_the_sketch_normal_is_an_internal_failure() {
        let mut s = sketch();
        let id = push_line(&mut s, p(0.0, 0.0), Point3::new(0.0, 0.0, 1.0));
        let err = s.add_offset2(&input(&s, &[id], 0.3)).unwrap_err();
        assert_eq!(
            err,
            SketchError::InternalValidation("offset_direction_undefined")
        );
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
    }

    #[test]
    fn closed_circles_grow_outward_and_single_arcs_follow_their_direction() {
        let mut s = sketch();
        let circle = Circle3D::create_by_center(p(1.0, 1.0), Vector3::Z, 2.0).unwrap();
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        for (d, r) in [(0.3, 2.3), (-0.7, 1.3)] {
            let c = s.add_offset2(&input(&s, &[id], d)).unwrap();
            match curve_of(&s, c.child_curve_ids()[0]).curve {
                CurveGeometry::Circle(c) => {
                    assert!((c.radius() - r).abs() < 1e-12);
                    assert_eq!(c.center(), p(1.0, 1.0));
                }
                other => panic!("not a circle: {other:?}"),
            }
        }
        // A circle whose normal is −Z still flows counter-clockwise about the sketch normal.
        let flipped = Circle3D::create_by_center(p(1.0, 1.0), -Vector3::Z, 2.0).unwrap();
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(flipped), vec![]);
        let c = s.add_offset2(&input(&s, &[id], 0.3)).unwrap();
        match curve_of(&s, c.child_curve_ids()[0]).curve {
            CurveGeometry::Circle(c) => assert!((c.radius() - 2.3).abs() < 1e-12),
            other => panic!("not a circle: {other:?}"),
        }
        let arc = push_arc(&mut s, p(1.0, 1.0), 2.0, 0.0, FRAC_PI_2);
        let c = s.add_offset2(&input(&s, &[arc], 0.3)).unwrap();
        let a = arc_of(&s, c.child_curve_ids()[0]);
        assert!((a.radius() - 2.3).abs() < 1e-12);
        assert_eq!(a.center(), p(1.0, 1.0));
        assert!(a.start_angle().abs() < 1e-12);
        assert!((a.end_angle() - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn an_arc_reached_at_its_start_flows_clockwise() {
        // A: centre O, radius 2, (2, 0) → (0, 2). Chain [A, L] with L (2, 0) → (2, −3):
        // A is traversed backwards, so positive is inward; L flows −Y, right is −X.
        let mut s = sketch();
        let a = push_arc(&mut s, p(0.0, 0.0), 2.0, 0.0, FRAC_PI_2);
        let l = push_line(&mut s, p(2.0, 0.0), p(2.0, -3.0));
        let c = s.add_offset2(&input(&s, &[a, l], 0.3)).unwrap();
        let kids = c.child_curve_ids();
        assert!((arc_of(&s, kids[0]).radius() - 1.7).abs() < 1e-12);
        let child = line_of(&s, kids[1]);
        assert_near(child.start(), p(1.7, 0.0));
        assert_near(child.end(), p(1.7, -3.0));
        assert_eq!(
            curve_of(&s, kids[0]).point_refs()[1],
            curve_of(&s, kids[1]).point_refs()[0]
        );
        // Chain [L, A] with L (0, 5) → (0, 2): L flows −Y into A's end, so A runs
        // clockwise too; L's child lies on x = −0.3 and meets A's child on its circle.
        let mut s = sketch();
        let l = push_line(&mut s, p(0.0, 5.0), p(0.0, 2.0));
        let a = push_arc(&mut s, p(0.0, 0.0), 2.0, 0.0, FRAC_PI_2);
        let c = s.add_offset2(&input(&s, &[l, a], 0.3)).unwrap();
        let kids = c.child_curve_ids();
        let child = line_of(&s, kids[0]);
        assert!((child.start().x + 0.3).abs() < 1e-12);
        assert!((child.end().x + 0.3).abs() < 1e-12);
        let arc = arc_of(&s, kids[1]);
        assert!((arc.radius() - 1.7).abs() < 1e-12);
        assert!(arc.end_point().distance_to(child.end()) < 1e-9);
    }

    #[test]
    fn chain_children_meet_at_shared_joints() {
        let mut s = sketch();
        let l1 = push_line(&mut s, p(0.0, 0.0), p(2.0, 0.0));
        let l2 = push_line(&mut s, p(2.0, 0.0), p(2.0, 2.0));
        // Separating children are extended to meet.
        let c = s.add_offset2(&input(&s, &[l1, l2], 0.3)).unwrap();
        let kids = c.child_curve_ids();
        let (c1, c2) = (line_of(&s, kids[0]), line_of(&s, kids[1]));
        assert_near(c1.start(), p(0.0, -0.3));
        assert_near(c1.end(), p(2.3, -0.3));
        assert_near(c2.start(), p(2.3, -0.3));
        assert_near(c2.end(), p(2.3, 2.0));
        let (k1, k2) = (curve_of(&s, kids[0]), curve_of(&s, kids[1]));
        assert_eq!(k1.point_refs()[1], k2.point_refs()[0]);
        assert_ne!(k1.point_refs()[0], k2.point_refs()[1]);
        // Overlapping children are cut back.
        let c = s.add_offset2(&input(&s, &[l1, l2], -0.3)).unwrap();
        let kids = c.child_curve_ids();
        let (c1, c2) = (line_of(&s, kids[0]), line_of(&s, kids[1]));
        assert_near(c1.start(), p(0.0, 0.3));
        assert_near(c1.end(), p(1.7, 0.3));
        assert_near(c2.start(), p(1.7, 0.3));
        assert_near(c2.end(), p(1.7, 2.0));
        // The chain order sets the flow: [l2, l1] runs l2 backwards into l1 backwards.
        let c = s.add_offset2(&input(&s, &[l2, l1], 0.3)).unwrap();
        let kids = c.child_curve_ids();
        assert_near(line_of(&s, kids[0]).start(), p(1.7, 0.3));
        assert_near(line_of(&s, kids[0]).end(), p(1.7, 2.0));
        assert_near(line_of(&s, kids[1]).start(), p(0.0, 0.3));
    }

    #[test]
    fn a_closed_chain_gives_a_closed_child_chain() {
        let mut s = sketch();
        let corners = [p(0.0, 0.0), p(2.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)];
        let ids: Vec<EntityId> = (0..4)
            .map(|i| push_line(&mut s, corners[i], corners[(i + 1) % 4]))
            .collect();
        let c = s.add_offset2(&input(&s, &ids, 0.3)).unwrap();
        let kids = children(&s, &c);
        assert_eq!(kids.len(), 4);
        let expected = [p(-0.3, -0.3), p(2.3, -0.3), p(2.3, 2.3), p(-0.3, 2.3)];
        for i in 0..4 {
            let CurveGeometry::Line(l) = &kids[i].curve else {
                panic!("line")
            };
            assert_near(l.start(), expected[i]);
            assert_near(l.end(), expected[(i + 1) % 4]);
            assert_eq!(kids[i].point_refs()[1], kids[(i + 1) % 4].point_refs()[0]);
        }
    }

    #[test]
    fn children_have_fresh_flags_and_their_own_points() {
        let mut s = sketch();
        let l1 = push_line(&mut s, p(0.0, 0.0), p(2.0, 0.0));
        let l2 = push_line(&mut s, p(2.0, 0.0), p(2.0, 2.0));
        s.set_construction_state(&[l1, l2], SketchCurveConstructionState::Construction)
            .unwrap();
        for e in &mut s.entities {
            if let SketchEntity::Curve(c) = e {
                c.is_fixed = true;
            }
        }
        let c = s.add_offset2(&input(&s, &[l1, l2], 0.3)).unwrap();
        for child in children(&s, &c) {
            assert!(!child.is_fixed());
            assert!(!child.is_construction());
            assert!(child.is_visible());
            assert!(!child.is_reference());
            assert_eq!(child.point_refs().len(), 2);
            for r in child.point_refs() {
                assert!(matches!(s.entity_by_id(*r), Some(SketchEntity::Point(_))));
            }
        }
    }

    #[test]
    fn an_ellipse_offsets_to_a_spline_at_the_distance() {
        let mut s = sketch();
        let e = Ellipse3D::create(p(0.0, 0.0), Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
        let geometry = CurveGeometry::Ellipse(e);
        let id = s.push_curve(CurveKind::Ellipse, geometry.clone(), vec![]);
        let c = s.add_offset2(&input(&s, &[id], 0.1)).unwrap();
        let kids = children(&s, &c);
        assert_eq!(kids.len(), 1);
        let samples = spline_samples(&kids[0], 400);
        assert!(samples[0].distance_to(samples[400]) < 1e-9);
        for q in samples {
            assert!((distance_to(&geometry, q) - 0.1).abs() <= 1e-6, "{q:?}");
            assert!(q.x * q.x / 4.0 + q.y * q.y > 1.0);
        }
        // Inward past the tightest curvature (radius 0.5) the swallowtails are cut away and
        // what is left stays at the distance.
        let c = s.add_offset2(&input(&s, &[id], -0.6)).unwrap();
        let kids = children(&s, &c);
        for q in spline_samples(&kids[0], 400) {
            assert!((distance_to(&geometry, q) - 0.6).abs() <= 1e-5, "{q:?}");
        }
        // Inward past the minor radius nothing is left.
        let err = s.add_offset2(&input(&s, &[id], -1.2)).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("creation_failed"));
    }

    #[test]
    fn a_spline_child_joins_its_neighbours() {
        // An elliptical arc (2, 0) → (0, 1) counter-clockwise, then a line on to (−3, 1).
        let mut s = sketch();
        let arc = EllipticalArc3D::create(
            p(0.0, 0.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            1.0,
            0.0,
            FRAC_PI_2,
        )
        .unwrap();
        let geometry = CurveGeometry::EllipticalArc(arc);
        let ea = s.push_curve(CurveKind::EllipticalArc, geometry.clone(), vec![]);
        let l = push_line(&mut s, p(0.0, 1.0), p(-3.0, 1.0));
        let c = s.add_offset2(&input(&s, &[ea, l], 0.2)).unwrap();
        let kids = children(&s, &c);
        assert_eq!(kids[0].kind, CurveKind::ControlPointSpline);
        for q in spline_samples(&kids[0], 200) {
            assert!((distance_to(&geometry, q) - 0.2).abs() <= 1e-6, "{q:?}");
        }
        // Tangent joint: the line child starts where the spline child ends, on y = 1.2.
        let CurveGeometry::Line(line) = &kids[1].curve else {
            panic!("line")
        };
        assert_near(line.start(), p(0.0, 1.2));
        assert_eq!(kids[0].point_refs().last(), kids[1].point_refs().first());
    }

    #[test]
    fn a_vanishing_child_fails_or_drops_out() {
        let mut s = sketch();
        let small = push_arc(&mut s, p(0.0, 0.0), 0.2, 0.0, FRAC_PI_2);
        let before = s.entity_count();
        let err = s.add_offset2(&input(&s, &[small], -0.5)).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("creation_failed"));
        assert_eq!(
            err.message(),
            "failed to create constraint: offset creation failed"
        );
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let mut unmatched = input(&s, &[small], -0.5);
        unmatched.set_is_topology_matched(false);
        let err = s.add_offset2(&unmatched).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("no_geometry"));
        assert_eq!(
            err.message(),
            "failed to create constraint: the sketch offset created no geometry"
        );
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        // In a chain the survivors are kept.
        let l = push_line(&mut s, p(0.0, 0.2), p(-2.0, 0.2));
        let mut chain = input(&s, &[small, l], -0.5);
        chain.set_is_topology_matched(false);
        let c = s.add_offset2(&chain).unwrap();
        assert_eq!(c.child_curve_ids().len(), 1);
        let child = line_of(&s, c.child_curve_ids()[0]);
        assert_near(child.start(), p(0.0, -0.3));
        assert_near(child.end(), p(-2.0, -0.3));
        assert!(!c.is_topology_matched());
    }

    #[test]
    fn curves_that_are_not_a_simple_chain_fail() {
        let mut s = sketch();
        let a = push_line(&mut s, p(0.0, 0.0), p(1.0, 0.0));
        let b = push_line(&mut s, p(1.0, 0.0), p(2.0, 0.0));
        let c = push_line(&mut s, p(1.0, 0.0), p(1.0, 1.0));
        let err = s.add_offset2(&input(&s, &[a, b, c], 0.1)).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("not_simple_chain"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let circle = Circle3D::create_by_center(p(5.0, 0.0), Vector3::Z, 1.0).unwrap();
        let circle = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let err = s.add_offset2(&input(&s, &[a, circle], 0.1)).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("not_simple_chain"));
        let apart = push_line(&mut s, p(7.0, 7.0), p(8.0, 7.0));
        let err = s.add_offset2(&input(&s, &[a, apart], 0.1)).unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("could_not_offset"));
        assert_eq!(
            err.message(),
            "failed to create constraint: could not offset curves"
        );
    }

    #[test]
    fn the_dimension_point_must_lie_on_a_curve() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let mut off = input(&s, &[ab], 0.3);
        off.set_dimension_point(Some(p(3.0, 2.0)));
        let before = s.entity_count();
        let err = s.add_offset2(&off).unwrap_err();
        assert_eq!(
            err,
            SketchError::OffsetInput("dimension_point_not_on_curve")
        );
        assert_eq!(err.message(), "dimension point not on a curve");
        assert_eq!(s.entity_count(), before);
        assert!(s.add_two_sides_offset(&off, false).is_err());
        off.set_dimension_point(Some(p(3.0, 1.0)));
        let c = s.add_offset2(&off).unwrap();
        let dim = c.dimension().expect("dimension");
        assert!(s.dimensions().iter().any(|d| d.id() == dim));
        // On an ellipse the point is measured to the true nearest point.
        let e = Ellipse3D::create(p(10.0, 0.0), Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
        let id = s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(e), vec![]);
        let t: f64 = 0.7;
        let mut off = input(&s, &[id], 0.1);
        off.set_dimension_point(Some(p(10.0 + 2.0 * t.cos(), t.sin())));
        assert!(s.add_offset2(&off).is_ok());
    }

    #[test]
    fn two_sides_are_positive_then_negative_and_the_second_records_the_link() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let sides = s
            .add_two_sides_offset(&input(&s, &[ab], 0.3), true)
            .unwrap();
        assert_eq!(sides.len(), 2);
        assert_eq!(sides[0].distance(), 0.3);
        assert_eq!(sides[1].distance(), -0.3);
        assert_near(
            line_of(&s, sides[0].child_curve_ids()[0]).start(),
            p(1.0, 0.7),
        );
        assert_near(
            line_of(&s, sides[1].child_curve_ids()[0]).start(),
            p(1.0, 1.3),
        );
        assert!(!sides[0].is_linked());
        assert!(sides[1].is_linked());
        assert_ne!(sides[0].dimension(), sides[1].dimension());
        let sides = s
            .add_two_sides_offset(&input(&s, &[ab], 0.3), false)
            .unwrap();
        assert!(!sides[1].is_linked());
    }

    #[test]
    fn offset_parents_are_live_and_deletion_updates_the_constraint() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let off = input(&s, &[ab], 0.3);
        s.move_entities(
            &[crate::sketch::SketchEntityArg::Entity(ab)],
            &Matrix4::from_translation(Vector3::new(0.0, 2.0, 0.0)),
        )
        .expect("move AB");
        let constraints = s.add_two_sides_offset(&off, false).expect("offset");
        assert_eq!(constraints[0].parent_curve_ids(), &[ab]);
        assert_near(
            line_of(&s, constraints[0].child_curve_ids()[0]).start(),
            p(1.0, 2.7),
        );
        assert_eq!(s.offset_constraints().len(), 2);
        assert_eq!(s.dimensions().len(), 2);
        assert!(s.delete_entity(constraints[0].child_curve_ids()[0]));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.dimensions().len(), 1);
        assert_eq!(s.dimensions()[0].offset_constraint(), Some(0));
        assert_eq!(
            s.offset_constraints()[0].dimension(),
            Some(s.dimensions()[0].id())
        );
        assert!(s.delete_entity(ab));
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
        let before = s.entity_count();
        let err = s.add_offset2(&off).expect_err("deleted parent");
        assert_eq!(err, SketchError::OffsetInput("curve_not_in_sketch"));
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn deleting_one_child_of_a_chain_keeps_the_rest() {
        let mut s = sketch();
        let id1 = push_line(&mut s, p(0.0, 0.0), p(2.0, 0.0));
        let id2 = push_line(&mut s, p(2.0, 0.0), p(2.0, 2.0));
        // The dimension point on the second curve makes it the reference curve.
        let mut off = input(&s, &[id1, id2], 0.3);
        off.set_dimension_point(Some(p(2.0, 1.0)));
        let constraint = s.add_offset2(&off).unwrap();
        let kids = constraint.child_curve_ids().to_vec();
        assert!(s.delete_entity(kids[0]));
        assert_eq!(s.offset_constraints()[0].child_curve_ids(), &kids[1..]);
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id1, id2]);
        assert!(s.delete_entity(id1));
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id2]);
        assert!(s.offset_constraints()[0].dimension().is_some());
    }

    #[test]
    fn deleting_the_reference_curve_dissolves_the_offset_and_its_dimension() {
        // Without a dimension point the first input curve is the reference curve.
        let mut s = sketch();
        let id1 = push_line(&mut s, p(0.0, 0.0), p(2.0, 0.0));
        let id2 = push_line(&mut s, p(2.0, 0.0), p(2.0, 2.0));
        s.add_offset2(&input(&s, &[id1, id2], 0.3)).unwrap();
        let unrelated = push_line(&mut s, p(5.0, 5.0), p(6.0, 5.0));
        s.add_offset2(&input(&s, &[unrelated], 0.2)).unwrap();
        assert_eq!(s.dimensions().len(), 2);
        assert!(s.delete_entity(id1));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[unrelated]);
        assert_eq!(s.dimensions().len(), 1);
        assert_eq!(s.dimensions()[0].offset_constraint(), Some(0));
        // With the dimension point on the second curve, deleting that curve dissolves it.
        let id3 = push_line(&mut s, p(0.0, 9.0), p(2.0, 9.0));
        let id4 = push_line(&mut s, p(2.0, 9.0), p(2.0, 11.0));
        let mut off = input(&s, &[id3, id4], 0.3);
        off.set_dimension_point(Some(p(2.0, 10.0)));
        s.add_offset2(&off).unwrap();
        assert_eq!(s.offset_constraints().len(), 2);
        assert!(s.delete_entity(id4));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.dimensions().len(), 1);
        // The retired form has no reference curve: deleting one of two parents keeps it.
        let id5 = push_line(&mut s, p(0.0, 20.0), p(2.0, 20.0));
        let id6 = push_line(&mut s, p(2.0, 20.0), p(2.0, 22.0));
        let curves = vec![curve_of(&s, id5), curve_of(&s, id6)];
        s.add_offset(&curves, &ValueInput::Real(0.3), p(1.0, 20.0))
            .unwrap();
        assert!(s.delete_entity(id5));
        assert_eq!(s.offset_constraints().len(), 2);
        assert_eq!(s.offset_constraints()[1].parent_curve_ids(), &[id6]);
    }

    #[test]
    fn retired_add_offset_checks_in_order_and_never_matches_topology() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let curves = vec![curve_of(&s, ab)];
        let code3 = |e: &SketchError| assert_eq!(e.code(), SketchErrorCode::BadApiCallError);
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), p(1.0, 1.0))
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("curves"));
        code3(&err);
        // The base point is tested before the offset is evaluated.
        let err = s
            .add_offset(&curves, &ValueInput::Expression("nope".into()), p(9.0, 9.0))
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidGeometry("base_point_not_on_curve"));
        code3(&err);
        let err = s
            .add_offset(&curves, &ValueInput::Expression("nope".into()), p(1.0, 1.0))
            .unwrap_err();
        assert_eq!(err, SketchError::InvalidExpression);
        let point = s.add_raw_point(p(9.0, 9.0));
        let fake = SketchCurve::fresh(
            point,
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(p(0.0, 0.0), p(1.0, 0.0))),
            vec![],
        );
        let err = s
            .add_offset(&[fake], &ValueInput::Real(0.1), p(1.0, 1.0))
            .unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("invalid_curve"));
        let c = s
            .add_offset(&curves, &ValueInput::Real(0.1), p(1.0, 1.0))
            .unwrap();
        assert!(!c.is_topology_matched());
        assert!(c.dimension().is_none());
        assert_near(line_of(&s, c.child_curve_ids()[0]).start(), p(1.0, 0.9));
        assert!(s.delete_entity(ab));
        let err = s
            .add_offset(&curves, &ValueInput::Real(0.1), p(1.0, 1.0))
            .unwrap_err();
        assert_eq!(err, SketchError::OffsetInput("curve_not_in_sketch"));
    }

    #[test]
    fn retired_offset_takes_the_side_at_the_nearest_point_of_the_chain() {
        // A single line: a direction point below AB is right of its flow.
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let ids = s
            .offset(&[curve_of(&s, ab)], p(3.0, 0.0), Some(0.3))
            .unwrap();
        assert_near(line_of(&s, ids[0]).start(), p(1.0, 0.7));
        // A circle with the direction point outside grows.
        let circle = Circle3D::create_by_center(p(0.0, 0.0), Vector3::Z, 1.0).unwrap();
        let cid = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let ids = s
            .offset(&[curve_of(&s, cid)], p(3.0, 0.0), Some(0.3))
            .unwrap();
        match curve_of(&s, ids[0]).curve {
            CurveGeometry::Circle(c) => assert!((c.radius() - 1.3).abs() < 1e-12),
            other => panic!("not a circle: {other:?}"),
        }
        // The chain (0,0)→(2,0)→(2,2): (3, 1) is nearest the second line, right of its flow.
        let mut s = sketch();
        let l1 = push_line(&mut s, p(0.0, 0.0), p(2.0, 0.0));
        let l2 = push_line(&mut s, p(2.0, 0.0), p(2.0, 2.0));
        let chain = [curve_of(&s, l1), curve_of(&s, l2)];
        let ids = s.offset(&chain, p(3.0, 1.0), Some(0.3)).unwrap();
        assert_near(line_of(&s, ids[0]).start(), p(0.0, -0.3));
        assert_near(line_of(&s, ids[0]).end(), p(2.3, -0.3));
        assert_near(line_of(&s, ids[1]).end(), p(2.3, 2.0));
        // A negative offset goes to the side opposite the direction point.
        let ids = s.offset(&chain, p(3.0, 1.0), Some(-0.3)).unwrap();
        assert_near(line_of(&s, ids[0]).end(), p(1.7, 0.3));
        assert_near(line_of(&s, ids[1]).start(), p(1.7, 0.3));
    }

    #[test]
    fn retired_offset_without_a_distance_reaches_the_direction_point() {
        let mut s = sketch();
        let ab = push_ab(&mut s);
        let ids = s.offset(&[curve_of(&s, ab)], p(3.0, 3.0), None).unwrap();
        assert_near(line_of(&s, ids[0]).start(), p(1.0, 3.0));
        let ids = s
            .offset(&[curve_of(&s, ab)], p(3.0, 0.5), Some(1e-7))
            .unwrap();
        assert_near(line_of(&s, ids[0]).start(), p(1.0, 0.5));
        // A direction point on the chain gives a child on its parent.
        let ids = s.offset(&[curve_of(&s, ab)], p(3.0, 1.0), None).unwrap();
        let child = line_of(&s, ids[0]);
        assert_near(child.start(), p(1.0, 1.0));
        assert_near(child.end(), p(5.0, 1.0));
    }

    #[test]
    fn retired_offset_inputs_that_are_not_curves_of_the_sketch_are_internal_failures() {
        let mut s = sketch();
        let err = s.offset(&[], p(0.0, 0.0), None).unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("empty_curve_chain"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        let ab = push_ab(&mut s);
        let curve = curve_of(&s, ab);
        let other = &mut sketch();
        let err = other.offset(&[curve], p(0.0, 0.0), None).unwrap_err();
        assert_eq!(err, SketchError::InternalValidation("offset_entry"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        // The retired GeometricConstraints.addOffset refuses an empty array with code 3.
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), p(0.0, 0.0))
            .unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    }
}
