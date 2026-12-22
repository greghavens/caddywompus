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
}

impl OffsetConstraint {
    /// `parentCurves` getter: the originals' ids; resolve each through
    /// [`Sketch::entity_by_id`].
    #[must_use]
    pub fn parent_curve_ids(&self) -> &[EntityId] {
        &self.parent_curve_ids
    }

    /// Drop a deleted entity from the parent and child lists. Returns true when the
    /// constraint no longer relates anything — no parent or no child left — and must be
    /// retired together with its dimension.
    pub(crate) fn forget(&mut self, id: EntityId) -> bool {
        self.parent_curve_ids.retain(|p| *p != id);
        self.child_curve_ids.retain(|c| *c != id);
        self.parent_curve_ids.is_empty() || self.child_curve_ids.is_empty()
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
        };
        self.offsets.push(constraint.clone());
        constraint
    }

    /// `addOffset2(input) → OffsetConstraint`: creates the child curves, the offset
    /// constraint and its SketchOffsetCurvesDimension, whose text position is the input's
    /// dimension point, or the origin when unset. Fails with code 3 on the input checks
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
            Some(input.dimension_point().unwrap_or(Point3::ORIGIN)),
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
        let text_position = Some(input.dimension_point().unwrap_or(Point3::ORIGIN));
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
    use super::*;
    use crate::entity::SketchEntity;
    use crate::error::SketchErrorCode;
    use crate::sketch::Sketch;
    use cw_math::Matrix4;

    fn sketch() -> Sketch {
        Sketch::new("Offsets", Matrix4::IDENTITY)
    }

    fn curve_of(s: &Sketch, id: EntityId) -> SketchCurve {
        match s.entity_by_id(id).expect("entity") {
            SketchEntity::Curve(c) => c.clone(),
            _ => panic!("not a curve"),
        }
    }

    /// Pushes the §22.1/§22.5 seed line AB (A=(1, 1), B=(5, 1)) and returns an input over
    /// it with the given offset.
    fn ab_input(s: &mut Sketch, offset: ValueInput) -> OffsetConstraintInput {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        OffsetConstraintInput::new(vec![curve_of(s, id)], offset).expect("input")
    }

    /// The §22.1/§22.5 seed line AB (A=(1, 1), B=(5, 1)) as a curve value.
    fn ab_curve(s: &mut Sketch) -> SketchCurve {
        let line = SketchLine::new(Point3::new(1.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        curve_of(s, id)
    }

    fn line_of(curve: &SketchCurve) -> &SketchLine {
        match &curve.curve {
            CurveGeometry::Line(l) => l,
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn fresh_input_defaults_match_13_1() {
        let line = SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let input = OffsetConstraintInput::new(
            vec![SketchCurve::fresh(
                0,
                CurveKind::Line,
                CurveGeometry::Line(line),
                vec![],
            )],
            ValueInput::Real(0.0),
        )
        .expect("input");
        assert_eq!(input.curves().len(), 1);
        assert_eq!(input.offset(), &ValueInput::Real(0.0));
        assert_eq!(input.dimension_point(), None);
        assert!(input.is_topology_matched());
    }

    #[test]
    fn empty_curves_fail_code_3() {
        // §13.3: a null (here: empty) curves array fails code 3, at creation and at the setter.
        let err = OffsetConstraintInput::new(Vec::new(), ValueInput::Real(0.1))
            .expect_err("empty curves");
        assert!(matches!(err, SketchError::InvalidParameter("curves")));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let mut input = OffsetConstraintInput::new(
            vec![SketchCurve::fresh(
                0,
                CurveKind::Line,
                CurveGeometry::Line(SketchLine::new(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))),
                vec![],
            )],
            ValueInput::Real(0.1),
        )
        .expect("input");
        let err = input.set_curves(Vec::new()).expect_err("empty setter");
        assert!(matches!(err, SketchError::InvalidParameter("curves")));
        assert_eq!(input.curves().len(), 1); // the old array is kept
    }

    #[test]
    fn line_positive_moves_right_of_flow_22_5() {
        // §22.5: AB (A=(1,1), B=(5,1)) offset +0.3 → the child at y = 1 − 0.3 = 0.7.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let before = s.entity_count();
        let constraint = s.add_offset2(&input).expect("offset");
        assert_eq!(constraint.distance(), 0.3);
        assert!(constraint.is_topology_matched());
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        assert_eq!(constraint.child_curve_ids().len(), 1);
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(1.0, 1.0 - 0.3, 0.0));
        assert_eq!(line.end(), Point3::new(5.0, 1.0 - 0.3, 0.0));
        assert_eq!(s.entity_count(), before + 1);
        assert_eq!(s.offset_constraints().len(), 1);
    }

    #[test]
    fn line_negative_moves_left_of_flow() {
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(-0.3));
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(1.0, 1.0 + 0.3, 0.0));
        assert_eq!(line.end(), Point3::new(5.0, 1.0 + 0.3, 0.0));
    }

    #[test]
    fn line_follows_its_own_direction() {
        // A +Y line's right of flow is +X: (+Y) × Z = +X.
        let mut s = sketch();
        let line = SketchLine::new(Point3::ORIGIN, Point3::new(0.0, 2.0, 0.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        let line = line_of(&child);
        assert_eq!(line.start(), Point3::new(0.0 + 0.3, 0.0, 0.0));
        assert_eq!(line.end(), Point3::new(0.0 + 0.3, 2.0, 0.0));
    }

    #[test]
    fn unevaluable_offset_fails_code_3() {
        // §13.3: a value that cannot be evaluated as a length fails code 3.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Expression("d".into()));
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("expression");
        assert!(matches!(err, SketchError::InvalidArgument("offset")));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        // A non-finite real fails the same way (not a length).
        let input = ab_input(&mut s, ValueInput::Real(f64::NAN));
        assert!(matches!(
            s.add_offset2(&input).expect_err("nan"),
            SketchError::InvalidArgument("offset")
        ));
    }

    #[test]
    fn circle_positive_grows_radius() {
        // §13.1: a closed circle always flows CCW, so positive = outward.
        let mut s = sketch();
        let circle =
            Circle3D::create_proper(Point3::new(1.0, 1.0, 0.0), Vector3::Z, 2.0).expect("circle");
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(child.kind, CurveKind::Circle);
        match &child.curve {
            CurveGeometry::Circle(c) => {
                assert_eq!(c.radius(), 2.3);
                assert_eq!(c.center(), Point3::new(1.0, 1.0, 0.0));
            }
            _ => panic!("not a circle"),
        }
        // Negative: inward.
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.7))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        match &child.curve {
            CurveGeometry::Circle(c) => assert_eq!(c.radius(), 1.3),
            _ => panic!("not a circle"),
        }
    }

    #[test]
    fn arc_positive_grows_radius() {
        let mut s = sketch();
        let arc = Arc3D::create_proper(
            Point3::new(1.0, 1.0, 0.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(child.kind, CurveKind::Arc);
        match &child.curve {
            CurveGeometry::Arc(a) => {
                assert_eq!(a.radius(), 2.3);
                assert_eq!(a.center(), Point3::new(1.0, 1.0, 0.0));
                assert_eq!(a.start_angle(), 0.0);
                assert_eq!(a.end_angle(), std::f64::consts::FRAC_PI_2);
            }
            _ => panic!("not an arc"),
        }
    }

    #[test]
    fn vanished_arc_fails_when_matched() {
        // §13.1: an inward offset larger than the radius fails when topology is matched.
        let mut s = sketch();
        let arc = Arc3D::create_proper(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("vanished");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_curve_vanished")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
    }

    #[test]
    fn unmatched_drops_vanished_child() {
        // §13.1: with isTopologyMatched = false such curves may drop out.
        let mut s = sketch();
        let arc = Arc3D::create_proper(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let mut input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        input.set_is_topology_matched(false);
        let before = s.entity_count();
        let constraint = s.add_offset2(&input).expect("offset");
        assert!(constraint.child_curve_ids().is_empty());
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        assert!(!constraint.is_topology_matched());
        assert_eq!(s.entity_count(), before); // no child created
    }

    #[test]
    fn dimension_point_off_curve_fails_code_3() {
        // §13.3: a dimensionPoint not on any input curve fails code 3.
        let mut s = sketch();
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(3.0, 5.0, 0.0)));
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("off curve");
        assert!(matches!(
            err,
            SketchError::InvalidArgument("dimensionPoint")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn dimension_point_on_curve_accepted() {
        let mut s = sketch();
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        // (3, 1) lies on AB; an endpoint and a point off the segment both test too.
        input.set_dimension_point(Some(Point3::new(3.0, 1.0, 0.0)));
        assert!(s.add_offset2(&input).is_ok());
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(5.0, 1.0, 0.0))); // endpoint B
        assert!(s.add_offset2(&input).is_ok());
        let mut input = ab_input(&mut s, ValueInput::Real(0.3));
        input.set_dimension_point(Some(Point3::new(6.0, 1.0, 0.0))); // beyond B
        assert!(matches!(
            s.add_offset2(&input).expect_err("beyond"),
            SketchError::InvalidArgument("dimensionPoint")
        ));
    }

    #[test]
    fn two_sides_first_positive_second_negative_22_5() {
        // §22.5: the two-sided offset of AB by .3 returns y=.7 then 1.3; the first
        // parameter is 0.30 cm, the second −0.30 cm when independent.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let before = s.entity_count();
        let constraints = s.add_two_sides_offset(&input, false).expect("two sides");
        assert_eq!(constraints.len(), 2);
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
        let first = curve_of(&s, constraints[0].child_curve_ids()[0]);
        let second = curve_of(&s, constraints[1].child_curve_ids()[0]);
        assert_eq!(line_of(&first).start().y, 1.0 - 0.3);
        assert_eq!(line_of(&second).start().y, 1.0 + 0.3);
        assert_eq!(s.entity_count(), before + 2);
        assert_eq!(s.offset_constraints().len(), 2);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_children_are_fresh_flags() {
        // Item 30: §13.2 does not record the children's entity flags; the crate gives
        // them fresh flags (the mirror/pattern precedent) and empty point references.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraint = s.add_offset2(&input).expect("offset");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert!(child.is_visible);
        assert!(!child.is_fixed);
        assert!(!child.is_reference);
        assert!(!child.is_construction);
        assert!(!child.is_projected);
        assert!(child.point_refs.is_empty());
        assert_eq!(child.name, None);
    }

    #[test]
    fn chain_children_follow_chain_order() {
        // Two end-connected lines: each child follows its own parent's right vector.
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        assert_eq!(constraint.child_curve_ids().len(), 2);
        let first_curve = curve_of(&s, constraint.child_curve_ids()[0]);
        let second_curve = curve_of(&s, constraint.child_curve_ids()[1]);
        let first = line_of(&first_curve);
        let second = line_of(&second_curve);
        // +X flow → right is −Y; +Y flow → right is +X.
        assert_eq!(first.start(), Point3::new(0.0, -0.3, 0.0));
        assert_eq!(first.end(), Point3::new(2.0, -0.3, 0.0));
        assert_eq!(second.start(), Point3::new(2.3, 0.0, 0.0));
        assert_eq!(second.end(), Point3::new(2.3, 2.0, 0.0));
    }

    #[test]
    fn two_sides_link_flag_does_not_change_storage() {
        // Item 33: linkOffsets = true stores the same independent sides (the expression
        // link is unrepresentable without a parameter table).
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraints = s.add_two_sides_offset(&input, true).expect("linked");
        assert_eq!(constraints.len(), 2);
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
    }

    #[test]
    fn zero_distance_coincides_with_parent() {
        // Item 30 (U-70, §13.1): zero distance is unresolved in the reference; the crate
        // allows it and the children coincide with the parents.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.0));
        let constraint = s.add_offset2(&input).expect("zero");
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        assert_eq!(line_of(&child).start(), Point3::new(1.0, 1.0, 0.0));
        assert_eq!(line_of(&child).end(), Point3::new(5.0, 1.0, 0.0));
    }

    // --- Ignored pins: the crate's choice for each unconfirmed convention. ---

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_unsupported_variants_are_rejected() {
        // Item 28: Fusion offsets ellipses, conics and splines (§22.5: a spline offset
        // yields a SketchControlPointSpline with a hidden frame and zero listed controls
        // and frame lines); the crate rejects them at apply time.
        let mut s = sketch();
        let ellipse =
            cw_geom::Ellipse3D::create_proper(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0)
                .expect("ellipse");
        let id = s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(ellipse), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.1))
            .expect("input");
        let err = s.add_offset2(&input).expect_err("ellipse");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_unsupported_curve")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(s.entity_count() == 2); // origin + the ellipse only
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_arc_direction_is_extrapolated() {
        // Item 29: §13.1 records the outward rule for closed circles/ellipses only; the
        // crate applies it to arcs (travel CCW about the stored normal). A line parallel to
        // the sketch normal has no in-plane perpendicular: the crate rejects it.
        let mut s = sketch();
        let arc = Arc3D::create_proper(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            2.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let constraint = s.add_offset2(&input).expect("arc offset");
        match &curve_of(&s, constraint.child_curve_ids()[0]).curve {
            CurveGeometry::Arc(a) => assert_eq!(a.radius(), 2.3),
            _ => panic!("not an arc"),
        }
        // A vertical line: direction × Z is zero, so the offset direction is undefined.
        let vertical = SketchLine::new(Point3::ORIGIN, Point3::new(0.0, 0.0, 1.0));
        let id = s.push_curve(CurveKind::Line, CurveGeometry::Line(vertical), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(0.3))
            .expect("input");
        let err = s.add_offset2(&input).expect_err("vertical");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_direction_undefined")
        ));
    }

    #[test]
    fn a_vanishing_offset_fails_and_leaves_the_sketch_untouched() {
        // Item 31: the vanish failure is verified as a failure (§13.1); Fusion's code for it
        // is not recorded, and the crate reports code 3 (the InvalidGeometry family).
        let mut s = sketch();
        let arc = Arc3D::create_proper(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            0.2,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .expect("arc");
        let id = s.push_curve(CurveKind::Arc, CurveGeometry::Arc(arc), vec![]);
        let input = OffsetConstraintInput::new(vec![curve_of(&s, id)], ValueInput::Real(-0.5))
            .expect("input");
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("vanished");
        assert!(matches!(
            err,
            SketchError::InvalidGeometry("offset_curve_vanished")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_chain_children_are_per_curve() {
        // Item 32: the crate offsets each curve by its own right vector, so chain children
        // need not be end-connected at a corner (a miter would join them). §13.1's
        // per-curve counterpart rule supports the per-curve reading; Fusion's corner
        // handling is not recorded.
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let first_curve = curve_of(&s, constraint.child_curve_ids()[0]);
        let second_curve = curve_of(&s, constraint.child_curve_ids()[1]);
        let first = line_of(&first_curve);
        let second = line_of(&second_curve);
        // The corner (2, 0) offsets to (2, −0.3) on the first side and (2.3, 0) on the
        // second: a gap, not a miter joint.
        assert_ne!(first.end(), second.start());
        assert_eq!(first.end(), Point3::new(2.0, -0.3, 0.0));
        assert_eq!(second.start(), Point3::new(2.3, 0.0, 0.0));
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_link_offsets_stores_independent_sides() {
        // Item 33: §13.3/§22.5 — with linkOffsets = true the second side's parameter is
        // created with an expression that negates the first side's parameter; the crate
        // has no parameter table, so both sides are stored independently.
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let constraints = s.add_two_sides_offset(&input, true).expect("linked");
        assert_eq!(constraints[0].distance(), 0.3);
        assert_eq!(constraints[1].distance(), -0.3);
        // Nothing records the link: the two constraints are independent.
        assert_eq!(s.offset_constraints().len(), 2);
    }

    #[test]
    fn offset_rejections_report_code_3_and_leave_the_sketch_untouched() {
        // Item 34: the §13 rejections are code-3 failures (§13.3) that change nothing.
        let mut s = sketch();
        let expr = ab_input(&mut s, ValueInput::Expression("d".into()));
        let mut off_curve = ab_input(&mut s, ValueInput::Real(0.3));
        off_curve.set_dimension_point(Some(Point3::new(9.0, 9.0, 0.0)));
        let nonfinite = ab_input(&mut s, ValueInput::Real(f64::NAN));
        let before = s.entity_count();
        for input in [&expr, &off_curve, &nonfinite] {
            let err = s.add_offset2(input).expect_err("rejected");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
            let err = s.add_two_sides_offset(input, true).expect_err("rejected");
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert!(matches!(
            s.add_offset2(&expr).expect_err("expression"),
            SketchError::InvalidArgument("offset")
        ));
        assert!(matches!(
            s.add_offset2(&off_curve).expect_err("off-curve point"),
            SketchError::InvalidArgument("dimensionPoint")
        ));
        assert_eq!(s.entity_count(), before);
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
    }

    #[test]
    fn offset_parents_are_live_and_deletion_updates_the_constraint() {
        let mut s = sketch();
        let input = ab_input(&mut s, ValueInput::Real(0.3));
        let ab = input.curves()[0].id();
        // Move AB up by 2 after the input was built: the child follows the live geometry.
        s.move_entities(
            &[crate::sketch::SketchEntityArg::Entity(ab)],
            &Matrix4::from_translation(Vector3::new(0.0, 2.0, 0.0)),
        )
        .expect("move AB");
        let constraints = s.add_two_sides_offset(&input, false).expect("offset");
        assert_eq!(constraints[0].parent_curve_ids(), &[ab]);
        let child = curve_of(&s, constraints[0].child_curve_ids()[0]);
        assert_eq!(line_of(&child).start().y, 3.0 - 0.3);
        assert_eq!(s.offset_constraints().len(), 2);
        assert_eq!(s.dimensions().len(), 2);
        // Deleting the first side's child retires that offset and its dimension; the
        // second side's dimension now points at index 0.
        assert!(s.delete_entity(constraints[0].child_curve_ids()[0]));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.dimensions().len(), 1);
        assert_eq!(s.dimensions()[0].offset_constraint(), Some(0));
        assert_eq!(
            s.offset_constraints()[0].dimension(),
            Some(s.dimensions()[0].id())
        );
        assert_eq!(
            s.offset_constraints()[0].child_curve_ids(),
            constraints[1].child_curve_ids()
        );
        // Deleting the parent retires the remaining offset and its dimension.
        assert!(s.delete_entity(ab));
        assert!(s.offset_constraints().is_empty());
        assert!(s.dimensions().is_empty());
        // The input now names a deleted curve → code 3, untouched.
        let before = s.entity_count();
        let err = s.add_offset2(&input).expect_err("deleted parent");
        assert!(matches!(err, SketchError::InvalidArgument("curves")));
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn deleting_one_child_of_a_chain_keeps_the_rest() {
        let mut s = sketch();
        let l1 = SketchLine::new(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let l2 = SketchLine::new(Point3::new(2.0, 0.0, 0.0), Point3::new(2.0, 2.0, 0.0));
        let id1 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l1), vec![]);
        let id2 = s.push_curve(CurveKind::Line, CurveGeometry::Line(l2), vec![]);
        let input = OffsetConstraintInput::new(
            vec![curve_of(&s, id1), curve_of(&s, id2)],
            ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        let children = constraint.child_curve_ids().to_vec();
        assert!(s.delete_entity(children[0]));
        assert_eq!(s.offset_constraints()[0].child_curve_ids(), &children[1..]);
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id1, id2]);
        assert_eq!(s.dimensions().len(), 1);
        assert!(s.delete_entity(id1));
        assert_eq!(s.offset_constraints()[0].parent_curve_ids(), &[id2]);
        assert!(s.offset_constraints()[0].dimension().is_some());
    }
    // --- STEP 4c: the retired GeometricConstraints.addOffset (§11.2). ---

    #[test]
    fn retired_add_offset_topology_matched_false_22_4() {
        // §22.4: the retired addOffset([AB], .1, A) reports no topology matching — the
        // retired form never matches topology.
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let constraint = s
            .add_offset(
                std::slice::from_ref(&ab),
                &ValueInput::Real(0.1),
                Point3::new(1.0, 1.0, 0.0),
            )
            .expect("retired addOffset");
        assert!(!constraint.is_topology_matched());
        assert_eq!(constraint.distance(), 0.1);
        assert_eq!(constraint.parent_curve_ids().len(), 1);
        let child = curve_of(&s, constraint.child_curve_ids()[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 0.1),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_add_offset_check_order() {
        // Empty curves → code 3; basePoint on no curve → code 3;
        // the on-curve rejection beats an unevaluable offset (the offset is evaluated
        // only after the on-curve test).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), Point3::new(1.0, 1.0, 0.0))
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "curves has an unacceptable value");

        let far = Point3::new(9.0, 9.0, 0.0);
        let err = s
            .add_offset(std::slice::from_ref(&ab), &ValueInput::Real(0.1), far)
            .expect_err("off-curve");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "basePoint does not lie on any of the curves");

        // Off-curve basePoint with an unevaluable offset: the on-curve arm wins.
        let err = s
            .add_offset(
                std::slice::from_ref(&ab),
                &ValueInput::Expression("bogus".into()),
                far,
            )
            .expect_err("order");
        assert_eq!(err.message(), "basePoint does not lie on any of the curves");

        // On-curve basePoint with an unevaluable offset: code 3.
        let err = s
            .add_offset(
                &[ab],
                &ValueInput::Expression("bogus".into()),
                Point3::new(1.0, 1.0, 0.0),
            )
            .expect_err("offset");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "offset has an unacceptable value");
        // Nothing was committed by any failure.
        assert!(s.offset_constraints().is_empty());
    }

    // --- STEP 4c: the retired Sketch.offset (§6.5). ---

    #[test]
    fn retired_offset_side_from_direction_point() {
        // §6.5: the direction point picks the side the chain is offset to.
        // AB flows +X at y=1; the right-of-flow side is −Y (§22.5), so a direction
        // point below the line selects the negative-offset side.
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let below = Point3::new(3.0, 0.0, 0.0);
        let ids = s.offset(&[ab], below, Some(0.3)).expect("offset");
        assert_eq!(ids.len(), 1);
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 0.3),
            _ => panic!("not a line"),
        }
        let above = Point3::new(3.0, 2.0, 0.0);
        let mut s2 = sketch();
        let ab2 = ab_curve(&mut s2);
        let ids = s2.offset(&[ab2], above, Some(0.3)).expect("offset");
        let child = curve_of(&s2, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 + 0.3),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_offset_zero_offset_derives_distance_from_direction_point() {
        // §6.5: with no offset (or 0) the direction point sets the distance.
        // The direction point (3, -1) sits 2 units below the chain; the crate's reading
        // is the minimum distance to any input curve (item 49).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let dp = Point3::new(3.0, -1.0, 0.0);
        let ids = s.offset(&[ab], dp, None).expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start().y, 1.0 - 2.0),
            _ => panic!("not a line"),
        }
    }

    #[test]
    fn retired_offset_empty_chain_is_code_2() {
        // The empty ordered chain is an internal check (code 2), unlike
        // the null arms (code 3, quoted in the doc comment — item 50).
        let mut s = sketch();
        let err = s
            .offset(&[], Point3::new(3.0, 0.0, 0.0), None)
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(
            err.message(),
            "internal check failed: the ordered curve chain is empty"
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_side_unconfirmed() {
        // Item 48: the spec records the side only as the side directionPoint
        // indicates (§6.5). The crate reads it off the first curve's flow;
        // the multi-curve-chain and arc/circle radial generalisations are unverified.
        // This pin records the crate's choice on a circle: a direction point farther
        // than the radius is outward (positive, radius grows).
        let mut s = sketch();
        let circle =
            Circle3D::create_proper(Point3::new(0.0, 0.0, 0.0), Vector3::Z, 1.0).expect("circle");
        let id = s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![]);
        let ids = s
            .offset(&[curve_of(&s, id)], Point3::new(3.0, 0.0, 0.0), Some(0.3))
            .expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Circle(c) => assert_eq!(c.radius(), 1.3),
            _ => panic!("not a circle"),
        }
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_zero_distance_unconfirmed() {
        // Item 49: the direction point on the chain gives a zero-distance offset —
        // Fusion's behaviour there is not recorded. The crate commits a zero
        // offset constraint (the child coincides with the parent).
        let mut s = sketch();
        let ab = ab_curve(&mut s);
        let on_chain = Point3::new(3.0, 1.0, 0.0);
        let ids = s.offset(&[ab], on_chain, None).expect("offset");
        let child = curve_of(&s, ids[0]);
        match &child.curve {
            CurveGeometry::Line(l) => assert_eq!(l.start(), Point3::new(1.0, 1.0, 0.0)),
            _ => panic!("not a line"),
        }
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn retired_offset_null_empty_conflation() {
        // Item 50: Fusion distinguishes null (code 3) from empty (code 2 for
        // Sketch.offset); the crate's slice input cannot carry null, so every empty
        // input models the empty arm.
        let mut s = sketch();
        let err = s
            .offset(&[], Point3::new(3.0, 0.0, 0.0), None)
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        // The retired addOffset's per-entry foreign/non-curve arms are unrepresentable
        // through value-based inputs; the empty array is the only modelled arm.
        let err = s
            .add_offset(&[], &ValueInput::Real(0.1), Point3::new(1.0, 1.0, 0.0))
            .expect_err("empty");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "curves has an unacceptable value");
    }
}
